#include "driver_art.hpp"
#include "geometry.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace relay {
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

float headWidth(float y) {
    return .083f*rf::mix(.71f,1.03f,smooth((y+.093f)/.077f));
}

float faceRelief(float x,float y) {
    const float side=std::abs(x);
    const float nose=.016f*bump(x,y-.020f,.012f,.026f)+.024f*bump(x,y+.010f,.019f,.019f);
    const float cheeks=.007f*bump(side-.046f,y+.023f,.019f,.024f);
    const float brow=.005f*bump(side-.034f,y-.036f,.026f,.014f);
    const float sockets=.008f*bump(side-.034f,y-.016f,.020f,.014f);
    const float chin=.009f*bump(x,y+.074f,.030f,.014f);
    return nose+cheeks+brow-sockets+chin+.004f*bump(x,y+.043f,.025f,.010f);
}

V3 headPoint(V3 n) {
    const float y=n.y*headHeight;
    const float x=n.x*headWidth(y);
    return {x,y,n.z*headDepth+y*.08f+smooth((n.z-.24f)/.47f)*faceRelief(x,y)};
}

V3 facePoint(float x,float y,float offset) {
    const float u=x/headWidth(y), v=y/headHeight;
    const auto p=headPoint({u,v,std::sqrt(std::max(0.f,1.f-u*u-v*v))});
    return p+V3{0,0,offset};
}

V3 headNormal(V3 n) {
    const V3 tangent=rf::normalized(rf::cross(std::abs(n.y)>.94f?V3{1,0,0}:V3{0,1,0},n));
    const V3 bitangent=rf::cross(n,tangent);
    const V3 du=headPoint(rf::normalized(n+tangent*.002f))-headPoint(rf::normalized(n-tangent*.002f));
    const V3 dv=headPoint(rf::normalized(n+bitangent*.002f))-headPoint(rf::normalized(n-bitangent*.002f));
    return rf::normalized(rf::cross(du*1000.f,dv*1000.f));
}

void eyes(MeshBuilder& mesh,const DriverAppearance* appearance) {
    for (const float side:{-1.f,1.f}) {
        const auto vertex=[&](unsigned column,unsigned row) {
            constexpr float segments=12.f,rows=8.f;
            const float across=float(column)/segments*2.f-1.f;
            const float height=float(row)/rows*2.f-1.f;
            const float arc=std::sqrt(std::max(0.f,1.f-across*across));
            const float x=side*.035f+.015f*across;
            const float y=.014f+.002f*side*across+.0061f*height*arc;
            const float iris=std::hypot(across*.015f,y-.014f);
            Color color=blend({.59f,.61f,.60f,1},{.20f,.22f,.17f,1},1.f-smooth((iris-.0042f)/.0011f));
            color=blend(color,{.055f,.055f,.044f,1},1.f-smooth((iris-.0019f)/.0007f));
            const float lid=smooth((std::abs(height)-.75f)/.25f);
            const auto eyelid=appearance?complexion(height>0.f?Color{.52f,.39f,.32f,1}:Color{.85f,.74f,.66f,1},
                appearance):height>0.f?Color{.34f,.23f,.18f,1}:Color{.76f,.58f,.52f,1};
            color=blend(color,eyelid,lid);
            return gfx::Vertex{facePoint(x,y,.0027f+.0017f*arc*(1.f-height*height)),{0,0,1},color};
        };
        for (unsigned row=0;row<8;++row) for (unsigned column=0;column<12;++column)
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

void hair(MeshBuilder& mesh,const DriverAppearance* appearance) {
    constexpr unsigned around=32,rows=10;
    const auto vertex=[&](unsigned column,unsigned row) {
        const float angle=2.f*rf::pi*float(column%around)/float(around);
        const float side=std::sin(angle), front=std::cos(angle);
        const float hairline=hairlineAt(angle,appearance);
        const float polar=std::acos(hairline)*float(row)/float(rows);
        const V3 normal{side*std::sin(polar),std::cos(polar),front*std::sin(polar)};
        const float wave=std::sin((appearance && appearance->style==0u?21.f:13.f)*angle+5.f*polar);
        const float crown=appearance && appearance->style==3u?.0046f:.010f;
        const float lift=rf::mix(.0008f,crown,smooth((normal.y-hairline)/.65f))*(.91f+.08f*wave);
        const auto p=headPoint(normal)+normal*lift+V3{lift*.25f,0,0};
        const float tint=.94f+.13f*std::max(0.f,normal.y)+.07f*wave;
        return gfx::Vertex{p,headNormal(normal),colored(appearance?appearance->hair:Color{.119f,.088f,.063f,1},tint)};
    };
    for (unsigned row=0;row<rows;++row) for (unsigned column=0;column<around;++column)
        mesh.smoothQuad(vertex(column,row),vertex(column+1u,row),vertex(column+1u,row+1u),vertex(column,row+1u));
}

Mesh headMesh(bool helmet,bool detailed,const DriverAppearance* appearance=nullptr) {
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

    auto shell=gfx::makeSphere(detailed?44u:12u,detailed?30u:8u);
    for (auto& vertex:shell) {
        const auto unit=vertex.p*2.f;
        vertex.p=headPoint(unit);
        vertex.n=headNormal(unit);
        const float x=std::abs(vertex.p.x), y=vertex.p.y;
        const float front=smooth((unit.z-.33f)/.33f);
        const float underEye=bump(x-.036f,y-.012f,.021f,.017f);
        const float eyebrow=bump(x-.036f,y-.030f-.052f*(.035f-x),.018f,.0047f);
        const float nostrils=bump(x-.008f,y+.022f,.0053f,.0036f);
        const float lips=bump(x,y+.044f,.022f,.008f);
        vertex.c=blend({1.f,.96f,.92f,1},{.92f,.71f,.64f,1},.48f*front*bump(x-.043f,y+.018f,.033f,.034f));
        vertex.c=blend(vertex.c,{.66f,.50f,.46f,1},front*std::max(.39f*underEye,.72f*eyebrow));
        vertex.c=blend(vertex.c,{.47f,.29f,.24f,1},front*std::max(.59f*lips,.63f*nostrils));
        vertex.c=complexion(vertex.c,appearance);
        if (!detailed) {
            const float edge=appearance?hairlineAt(std::atan2(unit.x,unit.z),appearance):
                rf::mix(-.36f,.59f,smooth((unit.z+.73f)/1.59f));
            vertex.c=blend(vertex.c,appearance?appearance->hair:Color{.119f,.088f,.063f,1},smooth((unit.y-edge)/.12f));
        }
    }
    mesh.vertices=std::move(shell);
    if (detailed) {
        eyes(mesh,appearance);
        const auto features=gfx::makeSphere(12,7);
        for (float side:{-1.f,1.f}) {
            ellipsoid(mesh,features,{side*.081f,-.013f,-.014f},{.024f,.053f,.031f},complexion({1,.82f,.75f,1},appearance));
            ellipsoid(mesh,features,{side*.091f,-.010f,-.008f},{.009f,.028f,.019f},complexion({.86f,.59f,.51f,1},appearance));
        }
        hair(mesh,appearance);
        if (appearance && appearance->style==4u) {
            ellipsoid(mesh,features,{-.035f,-.023f,-.077f},{.064f,.063f,.051f},appearance->hair);
            ellipsoid(mesh,features,{-.048f,-.061f,-.073f},{.047f,.090f,.041f},colored(appearance->hair,.85f));
        }
    }
    return std::move(mesh.vertices);
}

Mesh torsoMesh(float beltedShoulder,bool detailed) {
    auto fabric=gfx::makeSphere(detailed?30u:12u,detailed?18u:9u);
    for (auto& vertex:fabric) {
        const auto n=vertex.p*2.f;
        const float y=n.y*.206f-.191f;
        // A broad shoulder yoke, a tapered chest and a soft fold at the waist.
        const float width=rf::mix(.147f,.224f,smooth((y+.35f)/.235f));
        const float x=n.x*width;
        vertex.p={x,y,n.z*.103f+.0035f*std::sin(55.f*y+8.f*x)*smooth(n.z)};
        const float seam=.045f*std::exp(-std::pow((y+.087f)/.009f,2.f));
        const float cloth=.91f+.08f*std::sin(42.f*y+18.f*x)*smooth(n.z)+seam;
        const float belt=detailed?(1.f-smooth((std::abs(x-beltedShoulder*(y+.188f)*.74f)-.018f)/.008f))*
            smooth((n.z-.40f)/.29f):0.f;
        vertex.c=blend(colored({},cloth),{.28f,.29f,.30f,1},belt);
        vertex.n=rf::normalized({n.x/width,n.y/.206f,n.z/.103f});
    }
    MeshBuilder mesh;
    mesh.vertices=std::move(fabric);
    const auto smoothSurface=gfx::makeSphere(detailed?12u:8u,detailed?7u:4u);
    ellipsoid(mesh,smoothSurface,{0,.005f,-.002f},{.100f,.064f,.101f},{.67f,.69f,.70f,1});
    return std::move(mesh.vertices);
}

Mat4 limbBasis(V3 a,V3 b,float width,float depth) {
    const auto axis=b-a;
    const auto up=rf::normalized(axis);
    const auto right=rf::normalized(rf::cross(std::abs(up.z)>.94f?V3{0,1,0}:V3{0,0,1},up))*width;
    const auto forward=rf::cross(rf::normalized(right),up)*depth;
    const auto center=(a+b)*.5f;
    return {{right.x,right.y,right.z,0,axis.x,axis.y,axis.z,0,
             forward.x,forward.y,forward.z,0,center.x,center.y,center.z,1}};
}

Mesh grippingHand(float side) {
    MeshBuilder mesh;
    const auto form=gfx::makeSphere(8,5);
    ellipsoid(mesh,form,{-.010f,0,-.029f},{.064f,.080f,.037f});
    // Fingers curve over the outer edge of the rim and close on its far side.
    for (unsigned i=0;i<4;++i) {
        const float y=(float(i)-1.5f)*.016f;
        const V3 knuckle{.012f,y,-.033f};
        const V3 bend{.028f-.003f*std::abs(float(i)-1.5f),y*.95f,.005f};
        const V3 tip{.007f,y*.89f,.024f};
        mesh.add(form,limbBasis(knuckle,bend,.018f,.019f));
        mesh.add(form,limbBasis(rf::mix(knuckle,bend,.67f),tip,.016f,.016f));
    }
    ellipsoid(mesh,form,{-.027f,side*.018f,-.022f},{.033f,.030f,.036f});
    mesh.add(form,limbBasis({-.028f,side*.025f,-.029f},{-.019f,side*.041f,.009f},.023f,.024f));
    return std::move(mesh.vertices);
}

Mat4 aroundX(float angle) {
    return rf::compose({}, {std::sin(angle*.5f),0,0,std::cos(angle*.5f)});
}

V3 seatedElbow(V3 shoulder,V3 wrist,float side,float stature) {
    const auto arm=wrist-shoulder;
    const float reach=std::max(.03f,rf::length(arm));
    const auto direction=arm/reach;
    const float armSize=rf::mix(.90f,1.f,smooth((stature-.74f)/.32f));
    const float upper=std::max(.307f*armSize,reach*.515f+.014f);
    const float fore=std::max(.291f*armSize,reach*.485f+.014f);
    const float midpoint=(upper*upper-fore*fore+reach*reach)/(2.f*reach);
    const float bend=std::sqrt(std::max(0.f,upper*upper-midpoint*midpoint));
    const auto down=rf::normalized(rf::projectOnPlane({side*.32f,-1.f,-.29f},direction));
    return shoulder+direction*midpoint+down*bend;
}
}

bool DriverAppearance::operator==(const DriverAppearance& other) const {
    const auto same=[](Color a,Color b) { return a.r==b.r && a.g==b.g && a.b==b.b && a.a==b.a; };
    return style==other.style && woman==other.woman && same(skin,other.skin) && same(hair,other.hair) &&
        same(jacket,other.jacket) && same(helmet,other.helmet);
}

DriverArt::DriverArt(gfx::Renderer& renderer) : renderer_(renderer) {
    limb_=renderer_.createMesh(gfx::makeSphere(8,5));
    neck_=renderer_.createMesh(gfx::makeSphere(12,8));
    torsoFar_=renderer_.createMesh(torsoMesh(0.f,false));
    for (unsigned i=0;i<2;++i) {
        const float side=i?1.f:-1.f;
        torso_[i]=renderer_.createMesh(torsoMesh(side,true));
        hand_[i]=renderer_.createMesh(grippingHand(side));
        civilian_[i]=renderer_.createMesh(headMesh(false,i==0));
        helmet_[i]=renderer_.createMesh(headMesh(true,i==0));
    }
}

DriverArt::~DriverArt() {
    renderer_.destroyMesh(limb_);
    renderer_.destroyMesh(neck_);
    renderer_.destroyMesh(torsoFar_);
    for (const auto& pair:{torso_,hand_,civilian_,helmet_,careerHeads_})
        for (const auto mesh:pair) if (mesh.value) renderer_.destroyMesh(mesh);
}

void DriverArt::draw(const VehicleArt& car,const Mat4& pose,const VehicleLook& look,float distance,uint64_t carId,
                     float time,unsigned detail,bool raceDriver,DriverView view,const DriverAppearance* appearance) {
    constexpr std::array range{26.f,39.f,55.f,70.f},nearRange{8.f,14.f,23.f,32.f};
    detail=std::min(detail,3u);
    if (distance>=range[detail] || !look.drawInCamera) return;

    constexpr std::array clothing{
        Color{.32f,.43f,.57f,1},Color{.50f,.47f,.40f,1},Color{.48f,.31f,.29f,1},Color{.36f,.42f,.34f,1}};
    constexpr std::array complexions{
        Color{.82f,.62f,.48f,1},Color{.67f,.46f,.33f,1},Color{.47f,.30f,.22f,1},Color{.72f,.55f,.42f,1}};
    constexpr std::array helmetPaint{
        Color{.99f,.94f,.87f,1},Color{.72f,.80f,.94f,1},Color{.97f,.61f,.41f,1},Color{.88f,.86f,.50f,1}};
    const unsigned style=unsigned(carId>>8u)%unsigned(clothing.size());
    const auto drawId=carId | (1ull<<39);
    const auto skinColor=appearance?appearance->skin:complexions[style];
    const auto helmetColor=appearance?appearance->helmet:helmetPaint[style];
    gfx::Material jacket{appearance?appearance->jacket:clothing[style]};
    gfx::Material face{raceDriver?helmetColor:appearance?Color{}:skinColor};
    jacket.castShadow=face.castShadow=false;
    jacket.castLocalShadow=face.castLocalShadow=false;
    jacket.surfaceWorld=face.surfaceWorld=false;
    jacket.roughness=.86f;
    face.diffuseWrap=raceDriver?.09f:.21f;
    face.roughness=raceDriver?.37f:.66f;

    const auto submit=[&](gfx::MeshId mesh,const gfx::Material& material,const Mat4& basis,unsigned part) {
        gfx::Draw driver;
        driver.mesh=mesh;
        driver.material=material;
        driver.modelMatrix=pose*basis;
        driver.objectId=drawId+part;
        driver.captureInProbes=false;
        renderer_.submit(driver);
    };

    const bool player=view!=DriverView::Exterior;
    const bool cockpit=view==DriverView::Cockpit;
    const float turn=rf::clamp(look.steering*1.8f,-1.f,1.f);
    const float phase=time*2.15f+float(style)*1.579f;
    const float yaw=turn*.27f+(look.reverse?.22f:0.f)+std::sin(phase*.42f)*.029f;
    const auto& fit=car.driverFit();
    const float stature=fit.stature;
    const auto head=fit.spine(.503f,look.brake)+V3{turn*.011f,std::sin(phase)*.003f,0};
    const auto collar=fit.spine(.370f,look.brake);
    const auto torso=objectBasis(collar,yaw*.13f)*aroundX(fit.backAngle(look.brake))*
        rf::compose({}, {},{rf::mix(1.f,stature,.38f),stature,rf::mix(1.f,stature,.44f)});
    const unsigned lod=distance<nearRange[detail]?0u:1u;
    if (!cockpit) {
        if (appearance && !raceDriver && (!careerAppearance_ || *careerAppearance_!=*appearance)) {
            std::array<gfx::MeshId,2> heads{};
            try {
                for (unsigned i=0;i<heads.size();++i)
                    heads[i]=renderer_.createMesh(headMesh(false,i==0,appearance));
            } catch (...) {
                for (const auto headMeshId:heads) if (headMeshId.value) renderer_.destroyMesh(headMeshId);
                throw;
            }
            for (const auto headMeshId:careerHeads_) if (headMeshId.value) renderer_.destroyMesh(headMeshId);
            careerHeads_=heads;
            careerAppearance_=*appearance;
        }
        submit(player && lod==0?torso_[fit.hips.x>0.f?1u:0u]:torsoFar_,jacket,torso,0);
        const auto headShape=raceDriver?helmet_[lod]:appearance?careerHeads_[lod]:civilian_[player?lod:1u];
        const auto width=appearance && appearance->woman && !raceDriver?.94f*stature:stature;
        submit(headShape,face,objectBasis(head,yaw)*aroundX(.018f+look.brake*.053f)*
            rf::compose({}, {},{width,stature,stature}),1);
        if (player && lod==0) {
            gfx::Material skin=face;
            skin.albedo=skinColor;
            skin.roughness=.73f;
            submit(neck_,skin,limbBasis(collar,head+V3{0,-.076f,-.028f}*stature,.082f*stature,.081f*stature),8);
        }
    }

    if (player && lod==0) {
        auto trousers=jacket;
        trousers.albedo={.095f,.113f,.127f,1};
        auto shoe=trousers;
        shoe.albedo={.047f,.051f,.058f,1};
        // The pelvis shell reaches the measured cushion, closing the gap
        // between the torso and thighs while the knee joints stay uncompressed.
        const float hipWidth=rf::mix(.276f,.307f,smooth((stature-.74f)/.32f));
        submit(limb_,trousers,rf::compose(fit.hips+V3{0,0,.009f},{},{hipWidth,.172f,.249f}),15u);
        for (unsigned side=0;side<fit.heels.size();++side) {
            const float sign=side==0?-1.f:1.f;
            const auto hip=fit.hips+V3{sign*.082f,0,.009f};
            const auto heel=fit.heels[side];
            const float legroom=smooth((heel.z-hip.z-.54f)/.32f);
            const auto knee=rf::mix(hip,heel,.49f)+V3{sign*.013f,rf::mix(.247f,.174f,legroom)*stature,0};
            const unsigned id=9u+side*3u;
            submit(limb_,trousers,limbBasis(hip,rf::mix(hip,knee,1.10f),.148f,.145f),id);
            submit(limb_,trousers,limbBasis(rf::mix(knee,hip,.13f),heel+V3{0,.028f,.018f},.098f,.104f),id+1u);
            const float brakePitch=side==0?.060f*look.brake:0.f;
            submit(limb_,shoe,limbBasis(heel-V3{0,.012f,.026f},heel+V3{0,.039f+brakePitch,.182f},.087f,.076f),id+2u);
        }
    }

    const auto& wheel=fit.rim;
    if ((!cockpit && lod!=0) || !wheel) return;
    gfx::Material hands=face;
    hands.albedo=raceDriver?Color{.22f,.24f,.27f,1}:skinColor;
    hands.roughness=.76f;
    // At full lock the driver lets the rim slide rather than crossing both arms.
    const float halfTurn=std::clamp(VehicleArt::steeringWheelAngle(look.steering),-1.10f,1.10f)*.5f;
    const auto grips=wheel->chassis*rf::compose({}, {0,0,std::sin(halfTurn),std::cos(halfTurn)});
    for (const float side:{-1.f,1.f}) {
        const float grip=side*(player?1.54f:1.12f);
        const V3 radial{std::sin(grip),std::cos(grip),0};
        const auto gripPoint=radial*wheel->radius;
        const V3 wrist=rf::transformPoint(grips,gripPoint-radial*.028f+V3{0,0,-.038f});
        const V3 shoulder=rf::transformPoint(torso,{side*.145f,-.066f,.004f});
        const auto elbow=seatedElbow(shoulder,wrist,side,stature);
        const unsigned part=side<0.f?2u:5u;
        if (!cockpit) submit(limb_,jacket,limbBasis(shoulder,rf::mix(shoulder,elbow,1.12f),.092f,.094f),part);
        submit(limb_,jacket,limbBasis(rf::mix(elbow,shoulder,.12f),rf::mix(elbow,wrist,1.055f),.073f,.069f),part+1u);
        if (player) {
            const float angle=(rf::pi*.5f-grip)*.5f;
            submit(hand_[side>0.f?1u:0u],hands,grips*rf::compose(gripPoint,{0,0,std::sin(angle),std::cos(angle)}),part+2u);
        } else {
            const auto hand=rf::transformPoint(grips,gripPoint+V3{0,0,-.037f});
            submit(limb_,hands,rf::compose(hand,{},V3{.064f,.078f,.057f}),part+2u);
        }
    }
}
}
