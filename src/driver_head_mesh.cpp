#include "driver_meshes.hpp"
#include "driver_art.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace relay::driver_mesh {
namespace {
constexpr float headHeight=.102f,headDepth=.092f;

void ellipsoid(MeshBuilder& mesh,const Mesh& source,V3 position,V3 size,Color color={}) {
    mesh.add(source,rf::compose(position,{},size),color);
}

float smooth(float t) {
    t=rf::clamp(t);
    return t*t*(3.f-2.f*t);
}

float bump(float x,float y,float xRadius,float yRadius) {
    x/=xRadius;
    y/=yRadius;
    return std::exp(-(x*x+y*y));
}

Color blend(Color a,Color b,float t) {
    return {rf::mix(a.r,b.r,t),rf::mix(a.g,b.g,t),rf::mix(a.b,b.b,t),1.f};
}

Color complexion(Color color,const DriverAppearance* appearance) {
    if (!appearance) return color;
    const auto skin=appearance->skin;
    return {color.r*skin.r,color.g*skin.g,color.b*skin.b,color.a};
}

struct FaceShape {
    float jaw,nose,cheeks,eyeTilt;
};

FaceShape faceShape(const DriverAppearance* appearance) {
    constexpr std::array shapes{
        FaceShape{.74f,1.03f,1.0f,.0021f}, FaceShape{.64f,.90f,1.14f,.0029f},
        FaceShape{.69f,.95f,1.08f,.0018f}, FaceShape{.77f,1.12f,.88f,.0012f},
        FaceShape{.66f,.94f,1.20f,.0023f}, FaceShape{.67f,.98f,1.05f,.0033f}
    };
    return shapes[(appearance?appearance->style:0u)%shapes.size()];
}

float headWidth(float y,const FaceShape& shape) {
    return .083f*rf::mix(shape.jaw,1.03f,smooth((y+.093f)/.077f));
}

float faceRelief(float x,float y,const FaceShape& shape) {
    const float side=std::abs(x);
    const float nose=shape.nose*(.014f*bump(x,y-.019f,.011f,.027f)+.023f*bump(x,y+.010f,.014f,.016f)+
        .005f*bump(side-.012f,y+.016f,.007f,.007f));
    const float cheeks=shape.cheeks*.0075f*bump(side-.047f,y+.015f,.019f,.023f);
    const float brow=.005f*bump(side-.034f,y-.036f,.026f,.014f);
    const float sockets=.0085f*bump(side-.034f,y-.016f,.020f,.013f);
    const float chin=.009f*bump(x,y+.074f,.030f,.014f);
    const float lip=.0048f*bump(x,y+.043f,.024f,.008f)-.0018f*bump(x,y+.027f,.005f,.008f);
    return nose+cheeks+brow-sockets+chin+lip;
}

V3 headPoint(V3 n,const FaceShape& shape) {
    const float y=n.y*headHeight;
    const float x=n.x*headWidth(y,shape);
    return {x,y,n.z*headDepth+y*.08f+smooth((n.z-.24f)/.47f)*faceRelief(x,y,shape)};
}

V3 facePoint(float x,float y,float offset,const FaceShape& shape) {
    const float u=x/headWidth(y,shape), v=y/headHeight;
    const auto p=headPoint({u,v,std::sqrt(std::max(0.f,1.f-u*u-v*v))},shape);
    return p+V3{0,0,offset};
}

V3 headNormal(V3 n,const FaceShape& shape) {
    const V3 tangent=rf::normalized(rf::cross(std::abs(n.y)>.94f?V3{1,0,0}:V3{0,1,0},n));
    const V3 bitangent=rf::cross(n,tangent);
    const V3 du=headPoint(rf::normalized(n+tangent*.002f),shape)-headPoint(rf::normalized(n-tangent*.002f),shape);
    const V3 dv=headPoint(rf::normalized(n+bitangent*.002f),shape)-headPoint(rf::normalized(n-bitangent*.002f),shape);
    return rf::normalized(rf::cross(du*1000.f,dv*1000.f));
}

void eyes(MeshBuilder& mesh,const DriverAppearance* appearance,const FaceShape& shape) {
    constexpr unsigned columns=14,rows=10;
    constexpr std::array irises{Color{.22f,.18f,.12f,1},Color{.18f,.20f,.17f,1},Color{.15f,.12f,.10f,1},
        Color{.18f,.24f,.27f,1}};
    const auto eyeColor=irises[(appearance?appearance->style:0u)%irises.size()];
    for (const float side:{-1.f,1.f}) {
        const auto vertex=[&](unsigned column,unsigned row) {
            const float across=float(column)/float(columns)*2.f-1.f;
            const float height=float(row)/float(rows)*2.f-1.f;
            const float arc=std::sqrt(std::max(0.f,1.f-across*across));
            const float x=side*.035f+.015f*across;
            const float center=.014f+shape.eyeTilt*side*across;
            const float y=center+.0063f*height*arc*(height>0.f?1.f:.77f);
            const float distance=std::hypot(across*.015f-side*.00062f,y-.0145f);
            const float iris=1.f-smooth((distance-.0043f)/.0010f);
            const float edge=smooth((distance-.0037f)/.0014f);
            Color color=blend({.61f,.63f,.62f,1},colored(eyeColor,1.f-.46f*edge),iris);
            color=blend(color,{.037f,.041f,.040f,1},1.f-smooth((distance-.0019f)/.00075f));
            color=blend(color,{.43f,.23f,.21f,1},.63f*smooth((-side*across-.78f)/.22f));
            const float lid=smooth((std::abs(height)-.75f)/.25f);
            const auto eyelid=complexion(height>0.f?Color{.48f,.36f,.31f,1}:Color{.88f,.77f,.70f,1},appearance);
            color=blend(color,eyelid,lid);
            const auto p=facePoint(x,y,.0022f+.0024f*arc*(1.f-height*height),shape);
            const float delta=.0004f;
            const auto dx=facePoint(x+delta,y,0,shape)-facePoint(x-delta,y,0,shape);
            const auto dy=facePoint(x,y+delta,0,shape)-facePoint(x,y-delta,0,shape);
            return gfx::Vertex{p,rf::normalized(rf::cross(dx*1000.f,dy*1000.f)),color};
        };
        for (unsigned row=0;row<rows;++row) for (unsigned column=0;column<columns;++column)
            mesh.smoothQuad(vertex(column,row),vertex(column+1u,row),vertex(column+1u,row+1u),vertex(column,row+1u));
    }
}

float hairlineAt(float angle,const DriverAppearance* appearance) {
    const float front=std::cos(angle);
    if (!appearance)
        return rf::mix(-.36f,.59f,smooth((front+.73f)/1.59f))+.032f*std::sin(3.f*angle);
    constexpr std::array rear{-.76f,-.21f,-.86f,-.17f,-.62f,-.37f};
    constexpr std::array fringe{.52f,.62f,.34f,.69f,.59f,.45f};
    const auto style=appearance->style%rear.size();
    const float sweep=.045f*std::sin(appearance->style==5u?angle:3.f*angle);
    return rf::mix(rear[style],fringe[style],smooth((front+.58f)/1.53f))+sweep;
}

void hair(MeshBuilder& mesh,const DriverAppearance* appearance,const FaceShape& shape) {
    constexpr unsigned around=40,rows=14;
    constexpr std::array crowns{.010f,.013f,.0095f,.0046f,.010f,.011f};
    constexpr std::array flows{12.f,9.f,11.f,15.f,8.f,10.f};
    constexpr std::array sweep{3.9f,-1.7f,3.8f,1.f,-4.2f,2.1f};
    const auto style=(appearance?appearance->style:0u)%crowns.size();
    const auto vertex=[&](unsigned column,unsigned row) {
        const float angle=2.f*rf::pi*float(column%around)/float(around);
        const float side=std::sin(angle), front=std::cos(angle);
        const float hairline=hairlineAt(angle,appearance);
        const float polar=std::acos(hairline)*float(row)/float(rows);
        const V3 normal{side*std::sin(polar),std::cos(polar),front*std::sin(polar)};
        const float wave=std::sin(flows[style]*angle+sweep[style]*polar)*std::sin(polar);
        const float clump=std::cos(angle*4.f-polar*1.7f)*std::sin(polar);
        const float crown=rf::mix(.0011f,crowns[style],smooth((normal.y-hairline)/.65f));
        const float lift=crown*(.94f+.095f*clump+.07f*wave);
        const auto p=headPoint(normal,shape)+normal*lift+V3{lift*.25f,0,0};
        const float dye=.92f+.14f*std::max(0.f,normal.y)+.056f*wave+.038f*clump;
        return gfx::Vertex{p,headNormal(normal,shape),colored(appearance?appearance->hair:Color{.119f,.088f,.063f,1},dye)};
    };
    for (unsigned row=0;row<rows;++row) for (unsigned column=0;column<around;++column)
        mesh.smoothQuad(vertex(column,row),vertex(column+1u,row),vertex(column+1u,row+1u),vertex(column,row+1u));
}

} // namespace

Mesh head(bool helmet,bool detailed,const DriverAppearance* appearance) {
    MeshBuilder mesh;
    if (helmet) {
        auto shell=gfx::makeSphere(detailed?20u:12u,detailed?12u:8u);
        for (auto& vertex:shell) {
            const auto sphere=vertex.p*2.f;
            const bool visor=sphere.z>.48f && sphere.y>-.11f && sphere.y<.45f;
            vertex.c=visor?Color{.11f,.17f,.22f,1}:
                std::abs(sphere.x)<.17f?Color{.94f,.99f,1.f,1}:Color{.46f,.48f,.51f,1};
        }
        ellipsoid(mesh,shell,{0,.007f,0},{.216f,.215f,.238f});
        if (detailed) {
            const auto trim=gfx::makeSphere(10,6);
            ellipsoid(mesh,trim,{0,-.029f,.084f},{.155f,.068f,.081f},{.38f,.43f,.47f,1.f});
            for (float side:{-1.f,1.f})
                ellipsoid(mesh,trim,{side*.102f,.011f,.034f},{.018f,.033f,.038f},{.11f,.14f,.18f,1.f});
        }
        return std::move(mesh.vertices);
    }

    const auto shape=faceShape(appearance);
    auto shell=gfx::makeSphere(detailed?48u:12u,detailed?34u:8u);
    for (auto& vertex:shell) {
        const auto unit=vertex.p*2.f;
        vertex.p=headPoint(unit,shape);
        vertex.n=headNormal(unit,shape);
        const float x=std::abs(vertex.p.x), y=vertex.p.y;
        const float front=smooth((unit.z-.33f)/.33f);
        const float underEye=bump(x-.036f,y-.012f,.021f,.017f);
        const float eyebrow=bump(x-.036f,y-.030f-.052f*(.035f-x),.018f,.0047f);
        const float nostrils=bump(x-.008f,y+.022f,.0053f,.0036f);
        const float lips=bump(x,y+.042f,.021f,.0075f);
        const float lipEdge=bump(x,y+.044f-.042f*x,.022f,.0026f);
        const float cheek=bump(x-.046f,y+.015f,.029f,.030f);
        vertex.c=blend({1.f,.96f,.92f,1},{.94f,.74f,.67f,1},.47f*front*cheek);
        vertex.c=blend(vertex.c,{.66f,.50f,.46f,1},front*std::max(.39f*underEye,.72f*eyebrow));
        vertex.c=blend(vertex.c,{.49f,.31f,.26f,1},front*std::max(.39f*lips+.29f*lipEdge,.63f*nostrils));
        vertex.c=complexion(vertex.c,appearance);
        if (!detailed) {
            const float edge=appearance?hairlineAt(std::atan2(unit.x,unit.z),appearance):
                rf::mix(-.36f,.59f,smooth((unit.z+.73f)/1.59f));
            vertex.c=blend(vertex.c,appearance?appearance->hair:Color{.119f,.088f,.063f,1},smooth((unit.y-edge)/.12f));
        }
    }
    mesh.vertices=std::move(shell);
    if (detailed) {
        eyes(mesh,appearance,shape);
        const auto features=gfx::makeSphere(12,7);
        for (float side:{-1.f,1.f}) {
            ellipsoid(mesh,features,{side*.079f,-.013f,-.016f},{.023f,.052f,.029f},complexion({1,.85f,.77f,1},appearance));
            ellipsoid(mesh,features,{side*.088f,-.011f,-.012f},{.008f,.026f,.016f},complexion({.68f,.44f,.38f,1},appearance));
            ellipsoid(mesh,features,{side*.089f,-.020f,-.006f},{.008f,.013f,.013f},complexion({.98f,.77f,.69f,1},appearance));
        }
        hair(mesh,appearance,shape);
        if (appearance && appearance->style==4u) {
            ellipsoid(mesh,features,{-.035f,-.023f,-.077f},{.064f,.063f,.051f},appearance->hair);
            ellipsoid(mesh,features,{-.048f,-.061f,-.073f},{.047f,.090f,.041f},colored(appearance->hair,.85f));
        }
    }
    return std::move(mesh.vertices);
}

} // namespace relay::driver_mesh
