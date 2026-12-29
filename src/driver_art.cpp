#include "driver_art.hpp"
#include "career_head_art.hpp"
#include "driver_meshes.hpp"
#include "scene/cockpit_art.hpp"
#include "geometry.hpp"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <utility>

namespace relay {
namespace {
void ellipsoid(MeshBuilder& mesh,const Mesh& source,V3 position,V3 size,Color color={}) {
    mesh.add(source,rf::compose(position,{},size),color);
}

float smooth(float t) {
    t=rf::clamp(t);
    return t*t*(3.f-2.f*t);
}

constexpr std::array civilianLooks{
    DriverAppearance{{.82f,.62f,.48f,1},{.12f,.079f,.049f,1},{},{},0u,false},
    DriverAppearance{{.67f,.46f,.33f,1},{.036f,.027f,.023f,1},{},{},1u,true},
    DriverAppearance{{.47f,.30f,.22f,1},{.043f,.033f,.028f,1},{},{},3u,false},
    DriverAppearance{{.72f,.55f,.42f,1},{.32f,.22f,.13f,1},{},{},5u,true}
};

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

struct SeatedArm { V3 elbow,wrist; };

struct ArmLengths {
    float upper,fore;
    float reach() const { return upper+fore-.017f; }
};

ArmLengths armLengths(float stature) {
    const float size=std::clamp(stature,.92f,1.035f);
    return {.286f*size,.257f*size};
}

SeatedArm seatedArm(V3 shoulder,V3 target,float side,ArmLengths length) {
    const auto offset=target-shoulder;
    const float distance=rf::length(offset);
    const auto direction=distance>.001f?offset/distance:V3{0,-1,0};
    const float reach=std::clamp(distance,.091f,length.reach());
    const float midpoint=(length.upper*length.upper-length.fore*length.fore+reach*reach)/(2.f*reach);
    const float bend=std::sqrt(std::max(0.f,length.upper*length.upper-midpoint*midpoint));
    auto bendPlane=rf::projectOnPlane({side*.43f,-1.f,-.29f},direction);
    if (rf::length(bendPlane)<.05f) bendPlane=rf::projectOnPlane({side,0,0},direction);
    return {shoulder+direction*midpoint+rf::normalized(bendPlane)*bend,shoulder+direction*reach};
}

gfx::MeshId uploadOccupantMesh(gfx::Renderer& renderer,Mesh mesh) {
    const auto indexed=gfx::indexTriangleSoup(mesh);
    return renderer.createIndexedMesh(indexed.vertices,indexed.indices);
}
}

bool DriverAppearance::operator==(const DriverAppearance& other) const {
    const auto same=[](Color a,Color b) { return a.r==b.r && a.g==b.g && a.b==b.b && a.a==b.a; };
    return style==other.style && woman==other.woman && same(skin,other.skin) && same(hair,other.hair) &&
        same(jacket,other.jacket) && same(helmet,other.helmet);
}

DriverArt::DriverArt(gfx::Renderer& renderer) : renderer_(renderer),cockpit_(std::make_unique<CockpitArt>(renderer)) {
    limb_=renderer_.createMesh(gfx::makeSphere(8,5));
    neck_=renderer_.createMesh(gfx::makeSphere(12,8));
    torsoNear_=uploadOccupantMesh(renderer_,driver_mesh::torso(true));
    torsoFar_=uploadOccupantMesh(renderer_,driver_mesh::torso(false));
    for (unsigned i=0;i<2;++i) {
        const float side=i?1.f:-1.f;
        restraint_[i]=uploadOccupantMesh(renderer_,driver_mesh::restraint(side));
        hand_[i]=renderer_.createMesh(grippingHand(side));
        for (unsigned style=0;style<civilian_.size();++style)
            civilian_[style][i]=uploadOccupantMesh(renderer_,driver_mesh::head(false,i==0u,&civilianLooks[style]));
        helmet_[i]=renderer_.createMesh(driver_mesh::head(true,i==0));
    }
}

DriverArt::~DriverArt() {
    renderer_.destroyMesh(limb_);
    renderer_.destroyMesh(neck_);
    renderer_.destroyMesh(torsoNear_);
    renderer_.destroyMesh(torsoFar_);
    for (const auto& pair:{restraint_,hand_,helmet_,careerHeads_})
        for (const auto mesh:pair) if (mesh.value) renderer_.destroyMesh(mesh);
    for (const auto& style:civilian_)
        for (const auto mesh:style) renderer_.destroyMesh(mesh);
}

void DriverArt::prepareCareerHead(unsigned character) {
    if (loadedCharacter_==character) return;
    careerHead_.reset();
    loadedCharacter_=character;
    try {
        careerHead_=std::make_unique<CareerHeadArt>(renderer_,character);
    } catch (const std::exception& error) {
        std::cerr<<"Apex Relay could not load the career head: "<<error.what()<<'\n';
    }
}

void DriverArt::draw(const VehicleArt& car,const Mat4& pose,const VehicleLook& look,float distance,uint64_t carId,
                     float time,unsigned detail,bool raceDriver,DriverView view,const DriverAppearance* appearance,
                     unsigned occupiedSeats) {
    if (!look.drawInCamera) return;
    constexpr std::array nearRange{9.f,15.f,24.f,34.f};
    constexpr std::array faceRange{3.8f,6.f,9.f,12.f};
    detail=std::min(detail,3u);
    const auto& cabin=car.driverFit();
    if (view==DriverView::Cockpit && car.usesFittedCockpit()) {
        // Keep the exterior driver and authored seat data untouched. The rim
        // transform is shared with the existing hand and forearm animation.
        auto local=cabin;
        local.rim=scene_detail::fittedRim(local.eyes);
        cockpit_->draw(car.model(),pose,local,look,carId);
        drawSeat(local,pose,look,carId,time,0u,true,true,raceDriver,view,appearance);
        return;
    }
    const bool near=distance<nearRange[detail] || view==DriverView::Cockpit;
    drawSeat(cabin,pose,look,carId,time,0u,near,distance<faceRange[detail] || (near && view!=DriverView::Exterior),
        raceDriver,view,appearance);
    if (raceDriver || occupiedSeats==1u) return;
    for (unsigned seat=1;seat<cabin.seats;++seat)
        if (occupiedSeats&(1u<<seat))
            drawSeat(cabin,pose,look,carId,time,seat,near,distance<faceRange[detail],false,DriverView::Exterior,nullptr);
}

void DriverArt::drawSeat(const DriverFit& cabin,const Mat4& pose,const VehicleLook& look,uint64_t carId,
                         float time,unsigned seat,bool near,bool headDetail,bool raceDriver,DriverView view,
                         const DriverAppearance* appearance) {
    const bool driver=seat==0u;
    const auto& fit=driver?static_cast<const SeatFit&>(cabin):cabin.passengers[seat-1u];
    constexpr std::array clothing{
        Color{.32f,.43f,.57f,1},Color{.50f,.47f,.40f,1},Color{.48f,.31f,.29f,1},Color{.36f,.42f,.34f,1}};
    constexpr std::array helmetPaint{
        Color{.99f,.94f,.87f,1},Color{.72f,.80f,.94f,1},Color{.97f,.61f,.41f,1},Color{.88f,.86f,.50f,1}};
    const unsigned style=(unsigned(carId>>8u)+seat*3u)%unsigned(clothing.size());
    const auto drawId=(carId | (1ull<<39))+seat*32u;
    const auto skinColor=appearance?appearance->skin:civilianLooks[style].skin;
    const auto helmetColor=appearance?appearance->helmet:helmetPaint[style];
    const bool player=view!=DriverView::Exterior;
    const bool cockpit=view==DriverView::Cockpit;
    const bool detailedClothing=(player && near) || headDetail;
    gfx::Material jacket{appearance?appearance->jacket:clothing[style]};
    gfx::Material face{raceDriver?helmetColor:Color{}};
    jacket.castShadow=face.castShadow=false;
    jacket.castLocalShadow=face.castLocalShadow=false;
    jacket.surfaceWorld=face.surfaceWorld=false;
    jacket.roughness=.86f;
    if (detailedClothing) {
        jacket.detail={232.f,.047f,.034f,.046f};
        jacket.sheen=.055f;
        jacket.indirectSpecular=.54f;
    }
    face.diffuseWrap=raceDriver?.09f:.21f;
    face.roughness=raceDriver?.37f:.66f;
    if (headDetail && !raceDriver) {
        face.subsurface=.13f;
        face.subsurfaceRadius=.004f;
        face.subsurfaceColor=tint(skinColor,{.90f,.64f,.54f,1});
    }

    const auto submit=[&](gfx::MeshId mesh,const gfx::Material& material,const Mat4& basis,unsigned part) {
        gfx::Draw driver;
        driver.mesh=mesh;
        driver.material=material;
        // Keep visor glass and the vehicle finish on the physical shading path.
        if (material.alphaMode==gfx::AlphaMode::Opaque || material.alphaMode==gfx::AlphaMode::Mask) {
            driver.material.celShaded=true;
            driver.material.subsurface=driver.material.sheen=0.f;
            driver.material.indirectSpecular=0.f;
        }
        driver.modelMatrix=pose*basis;
        driver.objectId=drawId+part;
        driver.captureInProbes=false;
        renderer_.submit(driver);
    };

    const float turn=rf::clamp(look.steering*1.8f,-1.f,1.f);
    const float phase=time*2.15f+float(style)*1.579f+float(seat)*.42f;
    const float yaw=driver?turn*.25f+(look.reverse?.22f:0.f)+std::sin(phase*.42f)*.030f:
        std::sin(phase*.28f)*.14f+std::copysign(.08f,fit.hips.x);
    const float brake=rf::clamp(look.brake)*(driver?.72f:1.f);
    const float stature=fit.stature;
    const auto sway=V3{turn*(driver?.011f:.017f),std::sin(phase)*.0028f,0}*stature;
    const auto head=fit.spine(.503f,brake)+sway;
    const auto collar=fit.spine(.370f,brake)+sway*.56f;
    const float width=rf::mix(1.f,stature,driver?.42f:.68f);
    const auto torso=objectBasis(collar,yaw*.13f)*aroundX(fit.backAngle(brake))*
        rf::compose({}, {},{width,stature,rf::mix(1.f,stature,.52f)});
    const unsigned lod=headDetail?0u:1u;
    if (!cockpit) {
        if (appearance && !raceDriver && lod==0u) prepareCareerHead(appearance->style);
        const bool realHead=appearance && !raceDriver && lod==0u && careerHead_;
        if (appearance && !raceDriver && !realHead) {
            if (!careerAppearance_ || *careerAppearance_!=*appearance) {
                for (auto& mesh:careerHeads_) {
                    if (mesh.value) renderer_.destroyMesh(mesh);
                    mesh={};
                }
                careerAppearance_=*appearance;
            }
            if (!careerHeads_[lod].value)
                careerHeads_[lod]=uploadOccupantMesh(renderer_,driver_mesh::head(false,lod==0u,appearance));
        }
        submit(detailedClothing?torsoNear_:torsoFar_,jacket,torso,0);
        if (detailedClothing) {
            auto webbing=jacket;
            webbing.albedo={};
            webbing.detail={174.f,.034f,.023f,.034f};
            webbing.roughness=.76f;
            submit(restraint_[fit.hips.x>0.f?1u:0u],webbing,torso,16u);
        }
        const auto headBasis=objectBasis(head,yaw)*aroundX(.016f+brake*.047f);
        if (realHead) {
            const float scale=stature*careerHead_->seatScale();
            unsigned part=18u;
            for (const auto& item:careerHead_->parts())
                submit(item.mesh,item.material,headBasis*rf::compose({}, {},{scale,scale,scale}),part++);
        } else {
            const auto headShape=raceDriver?helmet_[lod]:appearance?careerHeads_[lod]:civilian_[style][lod];
            const bool woman=appearance?appearance->woman:civilianLooks[style].woman;
            const auto headWidth=woman && !raceDriver?.94f*stature:stature;
            submit(headShape,face,headBasis*rf::compose({}, {},{headWidth,stature,stature}),1);
        }
        if (headDetail && !raceDriver) {
            gfx::Material skin=face;
            skin.albedo=skinColor;
            skin.roughness=.73f;
            submit(neck_,skin,limbBasis(collar,head+V3{0,realHead?-.10f:-.076f,-.028f}*stature,
                .082f*stature,.081f*stature),8);
        }
    }

    if (near) {
        auto trousers=jacket;
        trousers.albedo={.095f,.113f,.127f,1};
        auto shoe=trousers;
        shoe.albedo={.047f,.051f,.058f,1};
        // The pelvis shell reaches the measured cushion, closing the gap
        // between the torso and thighs while the knee joints stay uncompressed.
        const float hipWidth=.301f*width;
        submit(limb_,trousers,rf::compose(fit.hips+V3{0,0,.009f},{},{hipWidth,.162f*stature,.249f*stature}),15u);
        for (unsigned side=0;side<fit.heels.size();++side) {
            const float sign=side==0?-1.f:1.f;
            const auto hip=fit.hips+V3{sign*.082f*width,0,.009f};
            const auto heel=fit.heels[side];
            const float legroom=smooth((heel.z-hip.z-.44f)/.38f);
            const auto knee=rf::mix(hip,heel,.55f)+V3{sign*.015f,rf::mix(.222f,.152f,legroom)*stature,0};
            const unsigned id=9u+side*3u;
            submit(limb_,trousers,limbBasis(hip,rf::mix(hip,knee,1.09f),.148f*width,.145f*stature),id);
            submit(limb_,trousers,limbBasis(rf::mix(knee,hip,.13f),heel+V3{0,.028f,.018f},.098f*width,.104f*stature),id+1u);
            const float brakePitch=driver && side==0?.052f*brake:0.f;
            submit(limb_,shoe,limbBasis(heel-V3{0,.012f,.026f},heel+V3{0,.028f+brakePitch,.16f}*stature,
                .087f*width,.076f*stature),id+2u);
        }
    }

    if (!near) return;
    const auto& wheel=cabin.rim;
    const auto length=armLengths(stature);
    gfx::Material hands=face;
    hands.albedo=raceDriver?Color{.22f,.24f,.27f,1}:skinColor;
    hands.roughness=.76f;
    if (!driver || !wheel) {
        for (const float side:{-1.f,1.f}) {
            const auto shoulder=rf::transformPoint(torso,{side*.143f,-.062f,.005f});
            const auto arm=seatedArm(shoulder,fit.hips+V3{side*.101f,.116f,.218f}*stature,side,length);
            const unsigned part=side<0.f?2u:5u;
            submit(limb_,jacket,limbBasis(shoulder,arm.elbow,.088f*width,.088f*stature),part);
            submit(limb_,jacket,limbBasis(arm.elbow,arm.wrist,.069f*width,.064f*stature),part+1u);
            submit(limb_,hands,limbBasis(arm.wrist,arm.wrist+V3{0,-.026f,.066f}*stature,
                .061f*width,.047f*stature),part+2u);
        }
        return;
    }
    // At full lock the driver lets the rim slide rather than crossing both arms.
    const float wheelAngle=VehicleArt::steeringWheelAngle(look.steering);
    const float turnOnRim=std::clamp(wheelAngle,-.82f,.82f);
    const auto wheelPose=wheel->chassis*rf::compose({}, {0,0,std::sin(wheelAngle*.5f),std::cos(wheelAngle*.5f)});
    const auto contact=[&](float angle) {
        return V3{wheel->halfWidth*std::sin(angle),wheel->halfHeight*std::cos(angle),0};
    };
    for (const float side:{-1.f,1.f}) {
        const auto shoulder=rf::transformPoint(torso,{side*.145f,-.066f,.004f});
        const auto wristAt=[&](float angle) {
            const auto point=contact(angle+wheelAngle);
            return rf::transformPoint(wheelPose,point-rf::normalized(point)*.028f+V3{0,0,-.038f});
        };
        const float neutral=side*(player?1.53f:1.36f);
        float grip=neutral-turnOnRim;
        if (rf::distance(shoulder,wristAt(grip))>length.reach()) {
            // Let the hand slip toward its neutral grip when a full turn
            // would straighten the arm. It continues to follow the rim.
            if (rf::distance(shoulder,wristAt(neutral))<=length.reach()) {
                float reachable=neutral,far=grip;
                for (unsigned attempt=0;attempt<5u;++attempt) {
                    const float mid=(reachable+far)*.5f;
                    if (rf::distance(shoulder,wristAt(mid))<=length.reach()) reachable=mid;
                    else far=mid;
                }
                grip=reachable;
            } else {
                grip=neutral;
            }
        }
        const auto gripPoint=contact(grip+wheelAngle);
        const V3 target=wristAt(grip);
        const auto arm=seatedArm(shoulder,target,side,length);
        const unsigned part=side<0.f?2u:5u;
        if (!cockpit) submit(limb_,jacket,
            limbBasis(shoulder,rf::mix(shoulder,arm.elbow,1.085f),.092f*width,.094f*stature),part);
        submit(limb_,jacket,
            limbBasis(rf::mix(arm.elbow,shoulder,.09f),rf::mix(arm.elbow,arm.wrist,1.035f),
                .073f*width,.069f*stature),part+1u);
        const auto handOffset=arm.wrist-target;
        if (player) {
            const float angle=(rf::pi*.5f-grip-wheelAngle)*.5f;
            submit(hand_[side>0.f?1u:0u],hands,rf::compose(handOffset)*wheelPose*
                rf::compose(gripPoint,{0,0,std::sin(angle),std::cos(angle)}),part+2u);
        } else {
            const auto hand=handOffset+rf::transformPoint(wheelPose,gripPoint+V3{0,0,-.037f});
            submit(limb_,hands,rf::compose(hand,{},V3{.064f*width,.078f*stature,.057f*stature}),part+2u);
        }
    }
}
}
