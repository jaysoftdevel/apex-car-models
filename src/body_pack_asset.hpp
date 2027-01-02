#pragma once

#include "body_pack.hpp"
#include "workshop.hpp"
#include <jsd/assets.hpp>
#include <jsd/asset_package.hpp>
#include <jsd/rigid_upload.hpp>
#include <frontier/platform.hpp>
#include <array>
#include <atomic>
#include <cmath>
#include <iostream>
#include <iterator>
#include <mutex>
#include <stdexcept>

namespace relay::body_pack {

inline constexpr std::string_view prefix="Pack/";
inline constexpr std::array<std::string_view,6> names{"front","rear","skirts","wing","hood","arches"};
struct Choice {
    BodyPart part=BodyPart::Count;
    unsigned variant{};
    CrashPart panel=CrashPart::Count;
    bool selected(const BodyStyle& look) const { return part==BodyPart::Count || look[part]==variant; }
};

// Each GLB is for exactly one model. The six slots and their variants are
// independent, so mixing complete sets and single parts needs no extra models.
inline Choice choice(std::string_view name) {
    constexpr std::array panels{CrashPart::FrontBumper,CrashPart::RearBumper,CrashPart::LeftSkirt,
                                CrashPart::Wing,CrashPart::Hood,CrashPart::Count};
    const bool positive=name.ends_with("/pos");
    if (positive) name.remove_suffix(4);
    if (name.size()>=3 && name[name.size()-2]=='_') {
        const auto key=name.substr(0,name.size()-2);
        const auto variant=unsigned(name.back()-'0');
        for (unsigned i=0;i<names.size();++i) if (key==names[i]) {
            const auto part=bodyAeroParts[i];
            if (!variant || variant>=bodyOptionsFor(part) || (positive && part!=BodyPart::Skirts)) break;
            return {part,variant,positive?CrashPart::RightSkirt:panels[i]};
        }
    }
    throw std::runtime_error("Unrecognised body part "+std::string(name));
}

using Bounds=std::array<std::array<std::optional<BodyPackBounds>,bodyOptionsFor(BodyPart::Hood)>,bodyPartCount>;
struct Catalog {
    std::once_flag scanned,measured;
    std::atomic<bool> available{},ready{};
    Bounds bounds{};
};
inline Catalog& catalog(CarClass car) {
    static std::array<Catalog,carCount> entries;
    return entries.at(unsigned(car));
}
inline std::filesystem::path path(CarClass car) {
    return rf::executableDirectory()/"assets"/"vehicles"/"body"/(std::string(vehicleAssetStem(car))+".glb");
}
inline bool available(CarClass car) {
    if (!playableCar(car)) return false;
    auto& entry=catalog(car);
    std::call_once(entry.scanned,[&]{ entry.available=jsd::assetFileExists(path(car)); });
    return entry.available.load();
}
inline std::optional<BodyPackBounds> bounds(CarClass car,BodyPart part,unsigned variant) {
    if (unsigned(car)>=carCount || unsigned(part)>=bodyPartCount || !variant || variant>=bodyOptionsFor(part))
        return {};
    auto& entry=catalog(car);
    if (!entry.ready || !entry.available) return {};
    return entry.bounds[unsigned(part)][variant];
}

// A skirt purchase supplies two skins. Split the triangle stream once so a
// failed left sill does not detach the matching right one in a collision.
inline void splitSkirts(jsd::SceneAsset& pack) {
    const auto initial=pack.nodes.size();
    for (std::size_t n=0;n<initial;++n) {
        auto& node=pack.nodes[n];
        if (!node.name.starts_with("skirts_")) continue;
        jsd::AssetNode right;
        right.name=node.name+"/pos";
        std::vector<int> left;
        for (int index:node.meshes) {
            auto source=std::move(pack.meshes.at(index));
            std::array<jsd::MeshAsset,2> pieces;
            std::vector<unsigned> remap(source.vertices.size());
            for (std::size_t i=0;i<source.indices.size();i+=3) {
                const auto x=source.vertices[source.indices[i]].p.x;
                auto& piece=pieces[x>0.f];
                for (unsigned k=0;k<3;++k) {
                    const auto v=source.indices[i+k];
                    if ((x>0.f)!=(source.vertices[v].p.x>0.f))
                        throw std::runtime_error("Skirt crosses the chassis centreline");
                    if (!remap[v]) {
                        piece.vertices.push_back(source.vertices[v]);
                        remap[v]=unsigned(piece.vertices.size());
                    }
                    piece.indices.push_back(remap[v]-1u);
                }
            }
            bool used=false;
            for (unsigned side=0;side<2;++side) if (!pieces[side].indices.empty()) {
                auto& piece=pieces[side];
                piece.material=source.material;
                if (used) {
                    index=int(pack.meshes.size());
                    pack.meshes.emplace_back();
                }
                (side?right.meshes:left).push_back(index);
                pack.meshes[index]=std::move(piece);
                used=true;
            }
        }
        if (left.empty() || right.meshes.empty()) throw std::runtime_error("Both sill panels are required");
        node.meshes=std::move(left);
        pack.nodes.push_back(std::move(right));
    }
}

// Physical UVs travel with the chassis. Wrap the entire lower belt around
// a rounded rectangle. A common point on any two parts now has identical
// weave coordinates, even when combining different levels of trim.
inline void panelUV(rf::gfx::Vertex& vertex,BodyPart part,const CarSpec& spec) {
    const auto p=vertex.p;
    if (part==BodyPart::Hood || part==BodyPart::Wing) {
        vertex.u=p.x+.27f*p.y;
        vertex.v=p.z-.43f*p.y;
        return;
    }
    const float radius=spec.width*.34f;
    const float x0=spec.width*.5f-radius,z0=spec.length*.5f-radius;
    const float x=std::abs(p.x)-x0,z=std::abs(p.z)-z0;
    if (z<=0.f) {
        vertex.u=p.z;
        vertex.v=p.y-.66f*std::abs(p.x);
        return;
    }
    // Centreline is mirrored. There is no wrap discontinuity on the
    // nose or the diffuser, including on triangles crossing x=0.
    const float arc=x>0.f?radius*std::atan2(z,x):radius*.5f*rf::pi-x;
    const float radial=x>0.f?std::sqrt(x*x+z*z):z;
    vertex.u=std::copysign(z0+arc,p.z);
    vertex.v=p.y-.66f*(x0+radial);
}

// The cooker tags dedicated shell pigments. Reuse the largest one on
// the main body, including its original clear coat and texture indices.
// "Paint atlas" contains other surfaces on unrelated UV islands and is
// deliberately ineligible. In that case retain the matched GLB swatch.
inline int shellPaint(const jsd::SceneAsset& car) {
    std::vector<std::size_t> weights(car.materials.size());
    int best=-1;
    for (const auto& node:car.nodes) {
        if (node.name!="LOD0/body") continue;
        for (const int index:node.meshes) {
            const auto& mesh=car.meshes.at(index);
            if (mesh.material<0) continue;
            const auto& name=car.materials.at(mesh.material).name;
            if (!name.starts_with("Paint panel ") && name!="Paint") continue;
            auto& count=weights[mesh.material];
            count+=mesh.indices.empty()?mesh.vertices.size():mesh.indices.size();
            if (best<0 || count>weights[best]) best=mesh.material;
        }
    }
    return best;
}

// Transfer a complete, validated rigid pack or none of it. These panels
// never participate in tyre fitting, optics extraction or the stock caster.
// Convert the common ground datum into the exact origin used by the cooker.
inline Bounds prepare(jsd::SceneAsset& pack,const CarSpec& spec) {
    if (!pack.lights.empty() || !pack.images.empty() || !pack.skins.empty() || !pack.animations.empty())
        throw std::runtime_error("Body packs require rigid, untextured panels");
    Bounds result{};
    std::vector<bool> used(pack.meshes.size());
    for (const auto& node:pack.nodes) {
        if (node.parent!=-1 || node.local.m!=Mat4::identity().m || node.meshes.empty() || node.name.ends_with("/pos"))
            throw std::runtime_error("Invalid body pack transform or parent");
        const auto key=choice(node.name);
        auto& box=result[unsigned(key.part)][key.variant];
        if (box) throw std::runtime_error("Duplicate body option "+node.name);
        for (int index:node.meshes) {
            auto& mesh=pack.meshes.at(index);
            if (used[index] || mesh.indices.empty() || mesh.indices.size()%3 || mesh.material<0 ||
                unsigned(mesh.material)>=pack.materials.size()) throw std::runtime_error("Invalid panel primitive");
            used[index]=true;
            const bool coated=pack.materials[mesh.material].name.starts_with("Paint");
            for (auto v:mesh.indices) if (v>=mesh.vertices.size()) throw std::runtime_error("Bad panel index");
            for (auto& vertex:mesh.vertices) {
                auto& p=vertex.p;
                if (!(std::abs(p.x)<spec.width*.5f+.55f && p.y>-.025f && p.y<spec.height+.75f &&
                      std::abs(p.z)<spec.length*.5f+.75f && std::isfinite(rf::length(vertex.n)) &&
                      std::isfinite(vertex.u) && std::isfinite(vertex.v)))
                    throw std::runtime_error("Panel outside vehicle envelope");
                if (!box) box=BodyPackBounds{p,p};
                auto& lo=box->min;
                auto& hi=box->max;
                lo={std::min(lo.x,p.x),std::min(lo.y,p.y),std::min(lo.z,p.z)};
                hi={std::max(hi.x,p.x),std::max(hi.y,p.y),std::max(hi.z,p.z)};
                if (coated) panelUV(vertex,key.part,spec);
                p.y-=spec.ride;
            }
        }
    }
    if (std::ranges::find(used,false)!=used.end()) throw std::runtime_error("Unused panel primitive");
    for (auto slot:bodyAeroParts)
        for (unsigned i=1;i<bodyOptionsFor(slot);++i)
            if (!result[unsigned(slot)][i]) throw std::runtime_error("Incomplete body pack");
    splitSkirts(pack);
    return result;
}

inline void attach(jsd::SceneAsset& base,CarClass car) {
    if (!available(car)) return;
    auto& entry=catalog(car);
    jsd::SceneAsset pack;
    Bounds measured;
    try {
        pack=jsd::loadGltf(path(car),{},jsd::MeshStorage::Indexed);
        measured=prepare(pack,carSpec(car));
    } catch (const std::exception& e) {
        jsd::RigidUpload::checkpoint(); // A cancelled prediction leaves the pack eligible.
        entry.available=false;
        std::clog<<"Apex Relay body pack "<<vehicleAssetStem(car)<<" disabled: "<<e.what()<<'\n';
        return;
    }
    const int paint=shellPaint(base);
    for (auto& mesh:pack.meshes) {
        if (paint>=0 && pack.materials[mesh.material].name.starts_with("Paint"))
            mesh.material=paint;
        else mesh.material+=int(base.materials.size());
    }
    for (auto& node:pack.nodes) {
        node.name.insert(0,prefix);
        for (auto& index:node.meshes) index+=int(base.meshes.size());
    }
    const auto append=[](auto& target,auto& source) {
        target.insert(target.end(),std::make_move_iterator(source.begin()),std::make_move_iterator(source.end()));
    };
    append(base.meshes,pack.meshes);
    append(base.materials,pack.materials);
    append(base.nodes,pack.nodes);
    std::call_once(entry.measured,[&]{ entry.bounds=measured;entry.ready=true; });
}

}
