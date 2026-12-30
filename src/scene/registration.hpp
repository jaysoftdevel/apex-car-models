#pragma once

#include <jsd/assets.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <string_view>
#include <string>

namespace relay::scene_detail {

// Numbering is stable across a model's LODs. Both the ink and the light
// falling from the plate lamps are baked in plate coordinates, so a dirty
// bumper carries its lettering through damage, replays and reflections.
inline void finishRegistration(jsd::SceneAsset& asset,unsigned serial) {
    constexpr int width=512, height=128;
    // Where a vehicle has no enamel mesh, fit a rear-facing plate at
    // the centreline of the fascia. Share both images across all LODs.
    std::array<bool,3> hasPlate{};
    const auto lod=[](std::string_view name) {
        return name.size()>4 && name.starts_with("LOD") && name[4]=='/' &&
               name[3]>='0' && name[3]<='2'?unsigned(name[3]-'0'):3u;
    };
    int index=-1;
    const auto install=[&](jsd::AssetMaterial plate) {
        plate.name="Glassport registration";
        plate.albedo=int(asset.images.size());
        plate.emissive=plate.albedo+1;
        plate.material.albedo={.84f,.86f,.87f,1.f};
        plate.material.metallic=.078f;
        plate.material.roughness=.38f;
        plate.material.clearcoat=.32f;
        plate.material.clearcoatRoughness=.24f;
        index=int(asset.materials.size());
        asset.materials.push_back(std::move(plate));
    };
    for (const auto& node:asset.nodes) for (const int part:node.meshes) {
        auto& mesh=asset.meshes.at(part);
        if (mesh.material<0 || mesh.vertices.empty()) continue;
        const auto& base=asset.materials.at(mesh.material);
        // The general "Plate" enamel is also used in gauge faces, washer
        // bottles and trim. Never change those shared materials in place.
        // A tagged GLB face is cooked into the same node as its bumper.
        // Re-use the mounted geometry so no second quad floats over it.
        if (!(base.name=="Registration plate" &&
              (node.name.ends_with("/bumper_rear") || node.name.ends_with("/body"))) &&
            !(base.name=="Plate" && node.name.ends_with("/rear_deck"))) continue;
        auto lo=mesh.vertices.front().p,hi=lo;
        for (const auto& vertex:mesh.vertices) {
            lo.x=std::min(lo.x,vertex.p.x); lo.y=std::min(lo.y,vertex.p.y); lo.z=std::min(lo.z,vertex.p.z);
            hi.x=std::max(hi.x,vertex.p.x); hi.y=std::max(hi.y,vertex.p.y); hi.z=std::max(hi.z,vertex.p.z);
        }
        const auto span=hi-lo;
        if (span.x<.19f || span.x>.57f || span.y<.048f || span.y>.19f || span.z>.052f) continue;
        if (lod(node.name)<3) hasPlate[lod(node.name)]=true;
        if (index<0) install(base);
        mesh.material=index;
        for (auto& vertex:mesh.vertices) {
            // The camera looks along +Z and its screen-right axis is -X.
            vertex.u=.006f+.988f*(hi.x-vertex.p.x)/span.x;
            vertex.v=.015f+.970f*(hi.y-vertex.p.y)/span.y;
        }
    }
    for (unsigned level=0;level<3;++level) {
        if (hasPlate[level]) continue;
        float rear=0.f;
        for (const auto& node:asset.nodes) if (lod(node.name)==level)
            for (const auto part:node.meshes) for (const auto& v:asset.meshes.at(part).vertices)
                if (std::abs(v.p.x)<.28f) rear=std::min(rear,v.p.z);
        if (rear> -1.f) continue;
        // The two commercial chassis carry a raised body on frame rails.
        const float y=rear< -4.f?.27f:rear< -3.f?.10f:-.038f;
        float z=0.f;
        for (const auto& node:asset.nodes) if (lod(node.name)==level)
            for (const auto part:node.meshes) for (const auto& v:asset.meshes.at(part).vertices)
                if (std::abs(v.p.x)<.30f && std::abs(v.p.y-y)<.085f) z=std::min(z,v.p.z);
        if (z>rear+.15f) z=rear;
        z-=.010f;
        if (index<0) install({});
        auto& mount=asset.nodes.emplace_back();
        mount.name="LOD"+std::to_string(level)+"/bumper_rear";
        mount.meshes.push_back(int(asset.meshes.size()));
        auto& face=asset.meshes.emplace_back();
        face.material=index;
        face.indices={0,1,2,0,2,3};
        for (const auto corner:{0,1,2,3}) {
            const bool right=corner>1, bottom=corner==1 || corner==2;
            auto& v=face.vertices.emplace_back();
            v.p={right?-.236f:.236f,y+(bottom?-.059f:.059f),z};
            v.n={0,0,-1};
            v.c={1,1,1,1};
            v.u=right?.994f:.006f;
            v.v=bottom?.985f:.015f;
        }
    }
    if (index<0) return;

    jsd::Image paint{width,height,4,{}};
    paint.rgba.resize(width*height*4);
    auto lit=paint;
    // Seven-row dies for the six stamped marks. Each die is clipped to
    // its own cell, including the bevel, before the atlas is mipmapped.
    using Die=std::array<unsigned,7>;
    constexpr std::array<Die,14> dies{{
        {14,17,19,21,25,17,14}, {4,12,4,4,4,4,14}, {14,17,1,2,4,8,31},
        {30,1,1,14,1,1,30},{2,6,10,18,31,2,2},{31,16,16,30,1,1,30},
        {14,16,16,30,17,17,14},{31,1,2,4,8,8,8},{14,17,17,14,17,17,14},
        {14,17,17,15,1,1,14},{14,17,17,31,17,17,17},{30,17,17,30,16,16,16},
        {17,17,10,4,10,17,17},{14,17,16,23,17,17,14}
    }};
    const unsigned run=100u+(serial*317u+79u)%900u;
    const std::array<unsigned,6> code{10u,11u,serial%2u?12u:13u,run/100u,(run/10u)%10u,run%10u};
    const auto stamp=[&](int x,int y) {
        constexpr int gapStart=70+3*59, gapEnd=gapStart+32;
        if (x>=gapStart && x<gapEnd) return x>=250 && x<275 && y>=57 && y<67;
        const int col=x-70-(x>=gapEnd?32:0),row=y-20;
        if (col<0 || col>=354 || row<0 || row>=84 || col%59>=50) return false;
        return bool(dies[code[col/59]][row/12] & (16u>>((col%59)/10)));
    };
    for (int y=0;y<height;++y) for (int x=0;x<width;++x) {
        const int edge=std::min({x,y,width-1-x,height-1-y});
        std::array<int,3> enamel{212,218,212};
        if (x<46) {
            enamel={16,58,98};
            const int dx=x-24,dy=y-42;
            if (std::abs(dx*dx+dy*dy-121)<27 || (y>=82 && y<91 && std::abs(dx)<9))
                enamel={234,190,75};
        }
        if (x>455 && x<487 && y>19 && y<43) enamel=y<26?std::array{164,40,19}:std::array{224,162,43};
        if (stamp(x,y)) enamel={13,30,42};
        else if (stamp(x-1,y-2)) enamel={129,144,148};
        else if (stamp(x+1,y+2)) enamel={242,245,243};
        if (edge<6) enamel=edge<4?std::array{23,32,41}:std::array{128,148,151};
        const unsigned n=(unsigned(y*width+x)*2654435761u)^(unsigned(x)*63313u);
        const int grain=int((n^(n>>11))&7u)-3;
        const float u=float(x)/width, v=float(y)/height;
        const float dx=std::abs(u-.5f)-.265f;
        const float light=.18f+.81f/(1.f+34.f*dx*dx+2.55f*v*v);
        const int offset=4*(y*width+x);
        for (int channel=0;channel<3;++channel) {
            const int value=enamel[channel]+grain;
            paint.rgba[offset+channel]=static_cast<unsigned char>(value);
            lit.rgba[offset+channel]=static_cast<unsigned char>(float(value)*light);
        }
        paint.rgba[offset+3]=lit.rgba[offset+3]=255u;
    }
    asset.images.push_back(std::move(paint));
    asset.images.push_back(std::move(lit));
}

} // namespace relay::scene_detail
