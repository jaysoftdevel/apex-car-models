#include "vehicle.hpp"
#include "vehicle/calibration.hpp"

#include <algorithm>
#include <cmath>

namespace relay {

using namespace vehicle_detail;

namespace {
float groundEffect(float heightDelta,float clearance,float sensitivity) {
    const float relative=heightDelta/clearance;
    const float suction=rf::clamp(1.f-relative*sensitivity,.20f,1.30f);
    const float attached=rf::clamp((relative+.93f)/.52f);
    return suction*rf::mix(.31f,1.f,attached);
}
bool adjustableFoil(const CarSpec& spec,AeroPart part) {
    return part==AeroRearWing || (part==AeroFront && spec.aero.floorClearance<.07f);
}
float stockIncidence(const CarSpec& spec,AeroPart part) {
    const auto& surface=spec.aero.surfaces[part];
    if (surface.span>0.f) return surface.incidenceDegrees;
    if (part==AeroFront) return 9.f;
    if (spec.aero.activeRearWing) return 9.f;
    return spec.aero.floorClearance<.07f?10.5f:8.f;
}
float liftPolar(float angle) {
    const float degrees=std::abs(angle)*(180.f/rf::pi);
    const float attached=rf::clamp(degrees,0.f,15.f);
    const float separated=1.f-.62f*smoothStep(15.f,36.f,degrees);
    return std::copysign(attached*separated,angle);
}
float bodyDrag(const Setup& setup,const Damage& damage,const AeroFlow& flow) {
    const float pressure=.5f*airDensity*flow.speed*flow.speed;
    return pressure*(setup.dragArea*(1.f+.26f*damage.aero)*(1.f+.73f*(1.f-flow.forward*flow.forward))+.02f);
}
struct PanelLoad { float down{}, drag{}; };
PanelLoad panelLoad(const CarSpec& spec,const Setup& setup,const Damage& damage,const AeroFlow& flow,AeroPart part) {
    const auto& surface=spec.aero.surfaces[part];
    if (surface.area==0.f || flow.forward<=0.f || flow.speed<.01f ||
        (part==AeroRearWing && damage.missing(CrashPart::Wing))) return {};
    const float stream=flow.speed*std::hypot(flow.forward,flow.vertical);
    const float pressure=.5f*airDensity*stream*stream*smoothStep(.06f,.88f,flow.forward);
    const float pitch=std::atan2(flow.vertical,flow.forward);
    const float clearance=spec.aero.floorClearance, crash=damage.aero, trim=setup.aeroTrim;
    float coefficient=surface.coefficient, dragCoefficient=0.f;
    const float kit=float(setup.aeroTier);
    if (adjustableFoil(spec,part)) {
        const float opening=part==AeroRearWing && spec.aero.activeRearWing?rf::clamp(flow.spoilerDeployment):1.f;
        const float angle=aeroIncidence(spec,setup,part,flow.spoilerDeployment)+pitch;
        const float span=surface.span>0.f?surface.span:
            spec.width*(part==AeroFront?.976f:spec.aero.activeRearWing?.698f:.88f);
        const float aspect=span*span/surface.area;
        if (surface.span>0.f) {
            // A cambered wing reaches zero lift slightly below its chord line.
            constexpr float camber=2.8f*rf::pi/180.f;
            const float slope=2.f*rf::pi/(1.f+2.f/(.80f*aspect));
            coefficient=slope*liftPolar(angle+camber)*rf::pi/180.f;
        } else coefficient*=liftPolar(angle)/stockIncidence(spec,part);
        coefficient*=opening*(1.f-.48f*crash)*(1.f+.071f*kit);
        if (part==AeroFront) coefficient*=rf::mix(1.f,groundEffect(flow.frontRideDelta,clearance,.30f),flow.frontGround);
        dragCoefficient=.038f*opening+coefficient*coefficient/(rf::pi*aspect*.78f);
    } else if (part==AeroFront) {
        const float ground=rf::mix(1.f,groundEffect(flow.frontRideDelta,clearance,.29f),flow.frontGround);
        const float fascia=damage.missing(CrashPart::FrontBumper)?.42f:damage.hoodLost?.62f:1.f;
        coefficient*=ground*rf::clamp(1.f-.84f*pitch,.35f,1.28f)*(1.f+.23f*trim)*(1.f-.52f*crash)*fascia;
        dragCoefficient=.037f+.035f*std::max(0.f,trim);
    } else if (part==AeroFloor || part==AeroDiffuser) {
        const bool floor=part==AeroFloor;
        const float height=floor?(flow.frontRideDelta+flow.rearRideDelta)*.5f:flow.rearRideDelta;
        const float rake=rf::clamp((flow.rearRideDelta-flow.frontRideDelta)/(clearance*1.6f),-1.f,1.f);
        const float support=floor?(flow.frontGround+flow.rearGround)*.5f:flow.rearGround;
        const float fascia=!floor && damage.missing(CrashPart::RearBumper)?.48f:1.f;
        coefficient*=groundEffect(height,clearance,floor?.55f:.42f)*rf::mix(.12f,1.f,support)*fascia*
            (1.f+.16f*rake-.19f*rake*rake)*
            (1.f+(floor?.13f:.21f)*trim)*(1.f-(floor?.28f:.56f)*crash);
        dragCoefficient=(floor?.013f:.041f)*(1.f+.18f*std::max(0.f,trim));
    } else {
        coefficient*=rf::clamp(1.f-1.2f*pitch,.35f,1.6f)*(1.f+.31f*crash);
    }
    return {pressure*surface.area*coefficient,pressure*surface.area*dragCoefficient};
}
}

V3 aeroCenter(const CarSpec& spec,AeroPart part,float deployment) {
    const auto& surface=spec.aero.surfaces[part];
    const float travel=part==AeroRearWing && spec.aero.activeRearWing?.107f*deployment:0.f;
    return {0.f,surface.height-spec.ride+travel,surface.station*spec.length};
}
float aeroIncidence(const CarSpec& spec,const Setup& setup,AeroPart part,float deployment) {
    if (!adjustableFoil(spec,part)) return 0.f;
    const float actuator=part==AeroRearWing && spec.aero.activeRearWing?-5.f*(1.f-deployment):0.f;
    const float trim=setup.aeroTrim*(part==AeroFront?2.6f:3.6f);
    return (stockIncidence(spec,part)+trim+actuator)*rf::pi/180.f;
}
AeroLoads aerodynamicLoads(const CarSpec& spec,const Setup& setup,const Damage& damage,const AeroFlow& flow) {
    AeroLoads loads;
    loads.drag=bodyDrag(setup,damage,flow);
    for (unsigned i=0;i<spec.aero.surfaces.size();++i) {
        const auto part=static_cast<AeroPart>(i);
        const auto force=panelLoad(spec,setup,damage,flow,part);
        const float frontShare=(aeroCenter(spec,part,flow.spoilerDeployment).z-spec.axlePosition(false))/spec.wheelbase;
        loads.surfaces[i]=force.down;
        loads.front+=force.down*frontShare;
        loads.rear+=force.down*(1.f-frontShare);
        loads.drag+=force.drag;
    }
    return loads;
}

void Vehicle::aerodynamics(jsd::PhysicsWorld& world,const Mat4& basis,V3 up,float dt,V3 wind) {
    const auto& s=spec();
    const V3 forward=axis(basis,{0,0,1}),side=axis(basis,{1,0,0});
    const V3 relativeAir=state.velocity-wind;
    if (s.aero.activeRearWing) {
        const float forwardSpeed=rf::dot(relativeAir,forward);
        if (damage.missing(CrashPart::Wing) || forwardSpeed<35.f/3.6f) spoilerRaised_=false;
        else if (forwardSpeed>100.f/3.6f) spoilerRaised_=true;
        spoilerDeployment=approach(spoilerDeployment,float(spoilerRaised_),1.85f,dt);
    }
    downforce=0.f;
    const float frontGround=(wheels[0].contactBlend+wheels[1].contactBlend)*.5f;
    const float rearGround=(wheels[2].contactBlend+wheels[3].contactBlend)*.5f;
    const auto sample=[&](V3 velocity) {
        const float airspeed=rf::length(velocity);
        const V3 movement=velocity/std::max(.01f,airspeed);
        return AeroFlow{airspeed,rf::clamp(rf::dot(movement,forward),-1.f,1.f),rf::dot(movement,up),
            rideDelta_[0],rideDelta_[1],spoilerDeployment,frontGround,rearGround};
    };
    world.force(body,rf::normalized(relativeAir)*(-bodyDrag(setup,damage,sample(relativeAir))));
    for (const auto& surface:s.aero.sides) {
        if (surface.area==0.f) continue;
        const V3 center=rf::transformPoint(basis,surface.center-V3{0,0,s.massCenter()});
        const V3 velocity=relativeAir+rf::cross(state.angularVelocity,center-state.position);
        const float crosswind=rf::dot(velocity,side);
        const float stream=rf::dot(velocity,forward);
        // Local side flow includes yaw velocity, so both panels resist rotation.
        const float pressure=.5f*airDensity*crosswind*std::hypot(crosswind,.52f*stream);
        world.forceAt(body,side*(-.64f*surface.area*pressure),center);
    }
    for (unsigned i=0;i<s.aero.surfaces.size();++i) {
        const auto part=static_cast<AeroPart>(i);
        if (s.aero.surfaces[i].area==0.f || (up.y<.18f && (part==AeroFloor || part==AeroDiffuser))) continue;
        const V3 center=rf::transformPoint(basis,aeroCenter(s,part,spoilerDeployment)-V3{0,0,s.massCenter()});
        const V3 velocity=relativeAir+rf::cross(state.angularVelocity,center-state.position);
        const V3 movement=rf::normalized(velocity);
        const auto loads=panelLoad(s,setup,damage,sample(velocity),part);
        if (loads.down==0.f && loads.drag==0.f) continue;
        const V3 normal=adjustableFoil(s,part)?rf::normalized(rf::cross(side,movement)):
            rf::normalized(movement*rf::dot(movement,up)-up);
        world.forceAt(body,normal*loads.down-movement*loads.drag,center);
        downforce-=normal.y*loads.down;
    }
}

} // namespace relay
