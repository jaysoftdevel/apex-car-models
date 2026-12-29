#pragma once

#include <jsd/assets.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <string_view>

namespace relay::vehicle_shadow {

inline constexpr std::string_view shellNode="shadow/body";
inline constexpr std::string_view tyreNode="shadow/tyre";

// Slice the exterior once, in asset space. Each slice stores the furthest
// extent along each normal, so holes between panels and glass are sealed.
// A small inset keeps the caster underneath the painted skin.
template<unsigned sides=16,unsigned sections=29>
inline jsd::MeshAsset shell(const jsd::SceneAsset& asset,float rear,float front) {
    using rf::V3;
    static_assert(sides%4==0);
    constexpr unsigned left=sides/2,top=sides/4,bottom=3*top;
    constexpr float inset=.024f;
    const float start=rear+inset,step=(front-rear-2.f*inset)/float(sections-1);
    if (step<.01f) return {};
    std::array<V3,sides> normals;
    for (unsigned j=0;j<sides;++j) {
        const float angle=2.f*rf::pi*float(j)/float(sides);
        normals[j]={std::cos(angle),std::sin(angle),0};
    }
    std::array<std::array<float,sides>,sections> support;
    for (auto& ring:support) ring.fill(-std::numeric_limits<float>::infinity());
    const auto pose=jsd::sampleAnimation(asset,-1,0.f);
    std::vector<V3> points;
    for (unsigned index=0;index<asset.nodes.size();++index) {
        const auto& node=asset.nodes[index];
        const std::string_view name=node.name;
        if (!name.starts_with("LOD2/")) continue;
        const auto group=name.substr(5);
        if (group!="body" && group!="hood_trim" && group!="rear_deck" && group!="windshield" &&
            !group.starts_with("window_") && !group.starts_with("bumper_") && !group.starts_with("skirt_")) continue;
        for (const int part:node.meshes) {
            const auto& mesh=asset.meshes.at(part);
            points.resize(mesh.vertices.size());
            for (unsigned i=0;i<points.size();++i)
                points[i]=rf::transformPoint(pose[index],mesh.vertices[i].p);
            const auto count=mesh.indices.empty()?points.size():mesh.indices.size();
            const auto at=[&](std::size_t n) { return points[mesh.indices.empty()?n:mesh.indices[n]]; };
            for (std::size_t i=0;i+2<count;i+=3) for (unsigned edge=0;edge<3;++edge) {
                auto a=at(i+edge),b=at(i+(edge+1)%3);
                if (b.z<a.z) std::swap(a,b);
                if (b.z-a.z<1e-6f) continue;
                const int first=std::max(0,int(std::ceil((a.z-start)/step)));
                for (int k=first;k<int(sections) && start+step*float(k)<=b.z;++k) {
                    const auto p=rf::mix(a,b,(start+step*float(k)-a.z)/(b.z-a.z));
                    for (unsigned j=0;j<sides;++j)
                        support[k][j]=std::max(support[k][j],rf::dot(p,normals[j]));
                }
            }
        }
    }

    // Radial samples have the same ordering on every ring, even where an
    // almost-flat roof meets the steeper glass. Skip incomplete end slices.
    jsd::MeshAsset mesh;
    for (unsigned k=0;k<sections;++k) {
        const auto& ring=support[k];
        if (!std::isfinite(ring[0]) || ring[0]+ring[left]<.20f || ring[top]+ring[bottom]<.10f) continue;
        const V3 center{(ring[0]-ring[left])*.5f,(ring[top]-ring[bottom])*.5f,start+step*float(k)};
        const auto base=unsigned(mesh.vertices.size());
        for (auto ray:normals) {
            float radius=std::numeric_limits<float>::infinity();
            for (unsigned i=0;i<sides;++i) {
                const float along=rf::dot(ray,normals[i]);
                if (along>.001f) radius=std::min(radius,(ring[i]-rf::dot(center,normals[i]))/along);
            }
            mesh.vertices.push_back({center+ray*std::max(.01f,radius-inset),ray});
        }
        if (base) for (unsigned j=0;j<sides;++j) {
            const unsigned a=base+j,b=base+(j+1)%sides;
            mesh.indices.insert(mesh.indices.end(),{a-sides,b-sides,a,b-sides,b,a});
        }
    }
    if (mesh.vertices.size()<sides*sections/2) return {};
    const auto last=unsigned(mesh.vertices.size())-sides;
    for (unsigned j=1;j+1<sides;++j)
        mesh.indices.insert(mesh.indices.end(),{0u,j+1,j,last,last+j,last+j+1});
    return mesh;
}

// Let the existing rigid asset own and release both meshes. They have no
// textures and are resident independently of the streamed LOD0 parts.
inline jsd::SceneAsset withCasters(jsd::SceneAsset asset,float rear,float front,bool detailed=false) {
    // Refine the roofline without submitting the full GLB to every shadow map.
    auto body=detailed?shell<24,45>(asset,rear,front):shell<>(asset,rear,front);
    if (detailed && body.vertices.empty()) body=shell<>(asset,rear,front);
    if (!body.vertices.empty()) {
        const auto append=[&](std::string_view name,jsd::MeshAsset mesh) {
            auto& node=asset.nodes.emplace_back();
            node.name=name;
            node.meshes.push_back(int(asset.meshes.size()));
            asset.meshes.push_back(std::move(mesh));
        };
        append(shellNode,std::move(body));
        jsd::MeshAsset wheel;
        wheel.vertices=rf::gfx::makeCylinder(detailed?32:16);
        for (auto& v:wheel.vertices) {
            v.p={v.p.y,-v.p.x,v.p.z};
            v.n={v.n.y,-v.n.x,v.n.z};
        }
        append(tyreNode,std::move(wheel));
    }
    return asset;
}

} // namespace relay::vehicle_shadow
