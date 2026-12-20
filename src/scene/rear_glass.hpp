#pragma once

#include <jsd/assets.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <string_view>

namespace relay::scene_detail {

inline constexpr std::string_view heatedRearGlass="Heated rear glass";
inline constexpr unsigned char clearPaneAlpha=128;

// The Foundry's heater filaments are subpixel tubes in the opaque trim
// mesh. Project their authored curves onto the sloping pane once at load.
// The normal glass pass then filters their coverage through its mip chain,
// without isolated opaque depth samples in AO, reflections or motion.
inline void bakeFoundryRearGlass(jsd::SceneAsset& asset) {
    std::array<jsd::MeshAsset*,3> glass{},trim{};
    for (const auto& node:asset.nodes) {
        const auto& name=node.name;
        if (!name.starts_with("LOD") || name.size()<6 || name[3]<'0' || name[3]>'2') continue;
        const auto level=unsigned(name[3]-'0');
        for (const auto index:node.meshes) {
            auto& mesh=asset.meshes.at(index);
            if (mesh.material<0) continue;
            const auto& material=asset.materials.at(mesh.material);
            if (name.ends_with("/window_rear") && material.name=="Window" && material.albedo<0)
                glass[level]=&mesh;
            if (name.ends_with("/body") && material.name=="Graphite trim")
                trim[level]=&mesh;
        }
    }
    for (unsigned i=0;i<glass.size();++i)
        if (!glass[i] || glass[i]->vertices.empty() || !trim[i] || trim[i]->indices.empty()) return;

    // Both meshes are in the same chassis coordinates. Restrict the
    // conversion to hairline, transverse facets within the pane bounds.
    auto lo=glass[0]->vertices.front().p,hi=lo;
    for (const auto& v:glass[0]->vertices) {
        lo={std::min(lo.x,v.p.x),std::min(lo.y,v.p.y),std::min(lo.z,v.p.z)};
        hi={std::max(hi.x,v.p.x),std::max(hi.y,v.p.y),std::max(hi.z,v.p.z)};
    }
    if (hi.x-lo.x<.2f || hi.z-lo.z<.2f) return;
    const auto inside=[&](rf::V3 p) {
        return p.x>=lo.x && p.x<=hi.x && p.y>=lo.y && p.y<=hi.y && p.z>=lo.z && p.z<=hi.z;
    };
    const auto u=[&](float x){ return .02f+.96f*(x-lo.x)/(hi.x-lo.x); };
    const auto v=[&](float z){ return .02f+.96f*(z-lo.z)/(hi.z-lo.z); };
    constexpr int width=256,height=1024;
    jsd::Image film{width,height,4,std::vector<unsigned char>(width*height*4,255)};
    for (std::size_t i=3;i<film.rgba.size();i+=4) film.rgba[i]=clearPaneAlpha;
    const auto edge=[&](rf::V3 a,rf::V3 b) {
        if (a.x>b.x) std::swap(a,b);
        const float left=u(a.x)*width-.5f,right=u(b.x)*width-.5f;
        if (right-left<.01f) return;
        for (int x=int(std::ceil(left));float(x)<=right;++x) {
            const float t=(float(x)-left)/(right-left);
            const float row=v(a.z+t*(b.z-a.z))*height-.5f;
            for (int y=int(row)-1;y<=int(row)+2;++y) {
                const float cover=std::clamp(1.35f-std::abs(float(y)-row),0.f,1.f);
                const auto offset=std::size_t(y*width+x)*4u;
                const auto alpha=static_cast<unsigned char>(clearPaneAlpha+127.f*cover);
                if (alpha<=film.rgba[offset+3]) continue;
                film.rgba[offset+3]=alpha;
                const auto tint=static_cast<unsigned char>(255.f-175.f*cover);
                for (int channel=0;channel<3;++channel) film.rgba[offset+channel]=tint;
            }
        }
    };
    std::array<std::vector<unsigned>,3> retained;
    for (unsigned level=0;level<trim.size();++level) {
        const auto& mesh=*trim[level];
        auto& kept=retained[level];
        kept.reserve(mesh.indices.size());
        for (std::size_t i=0;i<mesh.indices.size();i+=3) {
            const auto a=mesh.vertices.at(mesh.indices.at(i)).p;
            const auto b=mesh.vertices.at(mesh.indices.at(i+1)).p;
            const auto c=mesh.vertices.at(mesh.indices.at(i+2)).p;
            const float span=std::max({a.x,b.x,c.x})-std::min({a.x,b.x,c.x});
            const bool wire=inside(a) && inside(b) && inside(c) && span>.01f &&
                rf::length(rf::cross(b-a,c-a))<.005f*span &&
                std::max({rf::length(b-a),rf::length(c-b),rf::length(a-c)})<1.05f*span;
            if (!wire) kept.insert(kept.end(),mesh.indices.begin()+i,mesh.indices.begin()+i+3);
            else if (!level) { edge(a,b); edge(b,c); edge(c,a); }
        }
        if (kept.empty() || kept.size()==mesh.indices.size()) return;
    }
    auto material=asset.materials.at(glass[0]->material);
    material.name=heatedRearGlass;
    material.albedo=static_cast<int>(asset.images.size());
    asset.images.push_back(std::move(film));
    asset.materials.push_back(std::move(material));
    for (unsigned level=0;level<glass.size();++level) {
        trim[level]->indices=std::move(retained[level]);
        glass[level]->material=static_cast<int>(asset.materials.size()-1);
        for (auto& vertex:glass[level]->vertices) {
            vertex.u=u(vertex.p.x);
            vertex.v=v(vertex.p.z);
        }
    }
}

} // namespace relay::scene_detail
