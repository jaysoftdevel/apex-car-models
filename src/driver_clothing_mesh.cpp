#include "driver_meshes.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <utility>

namespace relay::driver_mesh {
namespace {

constexpr float torsoCenter=-.191f, torsoHeight=.206f, torsoDepth=.103f;

float smooth(float t) {
    t=rf::clamp(t);
    return t*t*(3.f-2.f*t);
}

float bodyWidth(float y) {
    return rf::mix(.147f,.224f,smooth((y+.35f)/.235f));
}

float transverseFold(float x,float y,float nx) {
    const float lower=std::exp(-std::pow((y+.253f)/.049f,2.f));
    return (.0034f+.0020f*lower)*std::sin(54.f*y+9.f*x+2.7f*std::abs(nx));
}

V3 garmentPoint(V3 n,bool detailed) {
    const float y=n.y*torsoHeight+torsoCenter, x=n.x*bodyWidth(y);
    return {x,y,n.z*torsoDepth+
        (detailed?transverseFold(x,y,n.x):.0035f*std::sin(55.f*y+8.f*x))*smooth(n.z)};
}

V3 chest(float x,float y,float lift) {
    const float u=x/bodyWidth(y), v=(y-torsoCenter)/torsoHeight;
    const auto p=garmentPoint({u,v,std::sqrt(std::max(0.f,1.f-u*u-v*v))},true);
    return p+V3{0,0,lift};
}

void seam(MeshBuilder& mesh,V3 a,V3 b,float halfWidth,Color dye) {
    constexpr unsigned pieces=12;
    const auto along=rf::normalized(b-a);
    const V3 across{-along.y,along.x,0};
    const auto vertex=[&](unsigned i,float side) {
        const auto station=rf::mix(a,b,float(i)/float(pieces))+across*(halfWidth*side);
        return gfx::Vertex{chest(station.x,station.y,.0021f),{0,0,1},dye};
    };
    for (unsigned i=0;i<pieces;++i)
        mesh.smoothQuad(vertex(i,-1.f),vertex(i+1u,-1.f),vertex(i+1u,1.f),vertex(i,1.f));
}

V3 strapPosition(float side,float t) {
    const float sweep=.014f*std::sin(t*rf::pi);
    return {side*(rf::mix(.146f,-.099f,t)-sweep),rf::mix(-.083f,-.305f,t),0};
}

} // namespace

Mesh torso(bool detailed) {
    auto fabric=gfx::makeSphere(detailed?36u:12u,detailed?24u:9u);
    for (auto& vertex:fabric) {
        const auto n=vertex.p*2.f;
        vertex.p=garmentPoint(n,detailed);
        const auto [x,y,z]=vertex.p;
        const float width=bodyWidth(y);
        const float yoke=.043f*std::exp(-std::pow((y+.092f-.12f*std::abs(x))/.009f,2.f));
        const float facing=smooth((n.z-.25f)/.55f);
        const float folds=.051f*std::sin(36.f*y+9.f*x+2.7f*std::abs(n.x))*facing;
        const float sides=std::exp(-std::pow((std::abs(x)-.152f)/.022f,2.f))*facing;
        vertex.c=colored({},.939f+folds+yoke-(detailed?.12f:.065f)*sides);
        vertex.n=rf::normalized({n.x/width,n.y/torsoHeight,n.z/torsoDepth});
    }
    MeshBuilder mesh{std::move(fabric)};
    const auto collar=gfx::makeSphere(detailed?14u:8u,detailed?8u:4u);
    mesh.add(collar,rf::compose({0,.004f,-.011f},{},{.123f,.058f,.114f}),{.72f,.73f,.75f,1});
    if (detailed) {
        const Color facing{.51f,.53f,.57f,1};
        const Color stitching{.76f,.78f,.82f,1};
        seam(mesh,{0,-.071f,0},{0,-.284f,0},.0043f,facing);
        for (const float side:{-1.f,1.f}) {
            seam(mesh,{side*.056f,-.023f,0},{0,-.074f,0},.008f,stitching);
            seam(mesh,{side*.145f,-.090f,0},{side*.101f,-.124f,0},.0028f,stitching);
        }
    }
    return std::move(mesh.vertices);
}

Mesh restraint(float outerSide) {
    MeshBuilder mesh;
    constexpr unsigned rows=20;
    constexpr float halfWidth=.020f;
    const V3 across{.66f,-outerSide*.75f,0};
    const auto vertex=[&](unsigned row,float cross,float lift,bool edge) {
        const auto point=strapPosition(outerSide,float(row)/float(rows))+across*(halfWidth*cross);
        const auto color=edge?Color{.127f,.134f,.146f,1}:Color{.057f,.063f,.073f,1};
        return gfx::Vertex{chest(point.x,point.y,lift),{0,0,1},color,cross*.020f,float(row)*.017f};
    };
    constexpr std::array lanes{-1.f,-.87f,.87f,1.f};
    for (unsigned row=0;row<rows;++row) for (unsigned lane=0;lane+1<lanes.size();++lane) {
        const bool edge=lane!=1u;
        mesh.smoothQuad(vertex(row,lanes[lane],.0058f,edge),vertex(row+1u,lanes[lane],.0058f,edge),
                        vertex(row+1u,lanes[lane+1u],.0058f,edge),vertex(row,lanes[lane+1u],.0058f,edge));
    }
    const auto hip=strapPosition(outerSide,1.f);
    const auto buckle=chest(hip.x,hip.y,.0084f);
    const auto casing=gfx::makeBox();
    mesh.box(casing,buckle,{.039f,.044f,.017f},{.090f,.095f,.102f,1});
    mesh.box(casing,buckle+V3{0,-.007f,.008f},{.023f,.015f,.003f},{.51f,.074f,.052f,1});
    return std::move(mesh.vertices);
}

} // namespace relay::driver_mesh
