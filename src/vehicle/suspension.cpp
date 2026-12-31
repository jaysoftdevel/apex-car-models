#include "vehicle.hpp"
#include "vehicle/calibration.hpp"
#include "vehicle/service_brakes.hpp"
#include "vehicle/tire_contact.hpp"
#include "vehicle/tire_smoke.hpp"
#include "vehicle/tire_wear.hpp"

#include <algorithm>
#include <array>
#include <cmath>

namespace relay {

using namespace vehicle_detail;

TireFeedback tireFeedback(const Wheel& wheel,const CarSpec& car,float servicePedal) {
    if (!wheel.grounded || wheel.normalLoad<60.f || wheel.normal.y<.26f || wheel.gripLimit<=0.f)
        return {};
    const float travel=std::max(std::abs(wheel.groundSpeed),std::abs(wheel.lateralSpeed));
    const float available=std::max(1.f,wheel.gripLimit*wheel.normalLoad);
    const float nominal=car.mass*gravity*.25f;
    const float load=smoothStep(.19f,.82f,wheel.normalLoad/nominal);
    const float motion=load*smoothStep(2.6f,10.f,travel);
    const float sign=std::copysign(1.f,wheel.groundSpeed);
    const float drag=std::max(0.f,-wheel.longitudinalSlipSpeed*sign);
    const float opposition=std::max(0.f,-wheel.longitudinalForce*sign)/available;
    const float pedal=smoothStep(.47f,.88f,servicePedal);
    const float cornerLoad=std::abs(wheel.lateralForce);
    const float radial=smoothStep(.43f,.93f,cornerLoad/nominal)*smoothStep(.36f,.82f,cornerLoad/available);
    const float sideScrub=smoothStep(.44f,2.55f,std::abs(wheel.lateralSpeed));
    const float parking=smoothStep(.07f,.45f,wheel.parkingBrakeTorque/(car.brakeTorque*.65f));
    return {
        motion*pedal*smoothStep(.40f,.90f,opposition)*smoothStep(.20f,3.2f,drag)*(1.f-.45f*parking),
        motion*parking*std::max(smoothStep(.56f,6.f,drag),.79f*sideScrub),
        motion*radial*sideScrub,
        motion*smoothStep(2.1f,9.7f,wheel.longitudinalSlipSpeed*sign)*(1.f-pedal)
    };
}

namespace {
// Use the same sample height and tyre footprint in the physics solver
// and on a fresh spawn, including overlapping highway and street levels.
float sampleSuspension(const TerrainSurface& track,V3 mount,V3 up,V3 direction,float radius,float tread,
                       float maxLength,GroundSample& patch,V3& samplePoint) {
    float length=up.y>.22f?(mount.y-track.elevationAt(mount))/up.y-radius:maxLength+1.f;
    samplePoint=mount-up*(length+radius);
    if (up.y>.22f && length<maxLength+.31f) {
        const auto solve=[&] {
            patch=track.tirePatch(samplePoint,direction,radius,tread);
            samplePoint.y=patch.height;
            length=(rf::dot(mount-samplePoint,patch.normal)-radius)/std::max(.30f,rf::dot(up,patch.normal));
        };
        solve();
        const V3 footprint=mount-up*length-patch.normal*radius;
        if (length<maxLength+.15f && rf::flatDistance(footprint,samplePoint)>.068f) {
            samplePoint=footprint;
            solve();
        }
    }
    return length;
}
}

void Vehicle::settleWheelContacts(const TerrainSurface& terrain) {
    const auto& car=spec();
    const auto basis=rf::compose(state.position,state.rotation);
    const auto up=axis(basis,{0,1,0});
    const float weight=car.operatingMass(fuel)*gravity;
    for (unsigned i=0;i<wheels.size();++i) {
        auto& wheel=wheels[i];
        const bool front=i<2;
        const float radius=car.radius(front),tread=car.tread(front);
        const float rest=car.ride+setup.rideOffset+wheelMountHeight-radius;
        const float limit=rest+car.reboundTravel();
        wheel.mount=rf::transformPoint(basis,car.wheelMount(i));
        const auto forward=axis(basis,{std::sin(wheel.steer),0,std::cos(wheel.steer)});
        GroundSample patch;
        V3 point{};
        const float length=missingWheel(i)?limit:
            sampleSuspension(terrain,wheel.mount,up,forward,radius,tread,limit,patch,point);
        wheel.grounded=length<limit && length>-.8f && up.y>.22f;
        wheel.contactBlend=wheel.grounded?1.f:0.f;
        wheel.normalLoad=wheel.compression=wheel.deflection=0.f;
        wheel.springLength=limit;
        wheel.normal={0,1,0};
        wheel.contact=wheel.mount-up*(limit+radius);
        if (!wheel.grounded) continue;
        wheel.surface=patch.material;
        wheel.contact=point;
        wheel.normal=patch.normal;
        const float load=weight*(front?car.frontWeight:1.f-car.frontWeight)*.5f;
        const float rate=roadTires.verticalRate*tread/.265f;
        const float coil=setup.spring*(front?1.04f:.96f)*(1.f-.20f*damage.tires[i]);
        const float spring=coil*rate/(coil+rate);
        wheel.compression=std::max(0.f,rest+load/spring-length);
        wheel.normalLoad=std::min(load*5.7f,wheel.compression*spring);
        wheel.deflection=std::min(.042f,wheel.normalLoad/rate);
        wheel.springLength=std::max(std::max(.039f,rest-car.bumpTravel()),length)+wheel.deflection;
    }
    previousWheels_=wheels;
    wheelTick_=0.f;
}

void Vehicle::suspension(jsd::PhysicsWorld& world,const TerrainSurface& track,float yawCorrection,float dt,
                         bool burnoutIntent,bool reusePatch) {
    const auto& s=spec();
    const auto& treadModel=roadTires;
    const float mass=s.operatingMass(fuel);
    const Mat4 basis=rf::compose(state.position,state.rotation);
    const V3 up=axis(basis,{0,1,0});
    const V3 fwd=axis(basis,{0,0,1});
    const V3 side=axis(basis,{1,0,0});
    rideDelta_={};
    const float curvature=std::tan(steering)/s.wheelbase;
    const float toe=steeringBias();
    const float contactResponse=rf::dampingWeight(19.f,dt);
    for (unsigned i=0;i<wheels.size();++i) {
        auto& wheel=wheels[i];
        const bool front=i<2;
        const float share=(front?s.frontWeight:1.f-s.frontWeight)*.5f;
        const float coil=setup.spring*(front?1.04f:.96f)*(1.f-.20f*damage.tires[i]);
        const float tireRate=treadModel.verticalRate*s.tread(front)/.265f;
        const float spring=coil*tireRate/(coil+tireRate);
        const float cornerMass=mass*share;
        const float radius=s.radius(front);
        const float stockLength=s.ride+wheelMountHeight-radius;
        const float staticLength=stockLength+setup.rideOffset;
        const float rest=staticLength+cornerMass*gravity/spring;
        const float minLength=std::max(.039f,staticLength-s.bumpTravel());
        const float maxLength=staticLength+s.reboundTravel();
        const auto mount=localWheel(i);
        wheel.mount=rf::transformPoint(basis,mount);
        wheel.steer=front?std::atan2(s.wheelbase*curvature,1.f-curvature*mount.x)+toe*(i==0?1.27f:.73f):0.f;
        if (missingWheel(i)) {
            wheel.grounded=false;
            wheel.contactBlend=0.f;
            wheel.normalLoad=wheel.compression=0.f;
            wheel.springLength=maxLength;
            wheel.contact=wheel.mount-up*maxLength;
            rideDelta_[front?0:1]+=.5f*(maxLength-stockLength);
            continue;
        }
        const V3 direction=fwd*std::cos(wheel.steer)+side*std::sin(wheel.steer);
        GroundSample patch;
        V3 samplePoint{};
        // Integrate suspension forces every physics tick. Between terrain
        // samples, a distant, settled tyre may advance on its contact plane.
        const float alignment=rf::dot(up,wheel.normal);
        const bool planar=reusePatch && wheel.grounded && wheel.normal.y>.985f && alignment>.98f &&
            wheel.surface.loose<.05f && wheel.normalLoad>100.f && wheel.skid<.1f &&
            rf::flatDistance(wheel.contact,wheel.mount)<.24f;
        float length{};
        if (planar) {
            length=(rf::dot(wheel.mount-wheel.contact,wheel.normal)-radius)/alignment;
            samplePoint=wheel.mount-up*length-wheel.normal*radius;
            patch={samplePoint.y,wheel.normal,wheel.surface};
        }
        if (!planar || length>=maxLength-.02f || length<=minLength+.02f)
            length=sampleSuspension(track,wheel.mount,up,direction,radius,s.tread(front),
                                    maxLength,patch,samplePoint);
        rideDelta_[front?0:1]+=.5f*(length-stockLength);
        wheel.grounded=length<maxLength && length>-.8f && up.y>.22f;
        wheel.contactBlend=rf::mix(wheel.contactBlend,wheel.grounded?1.f:0.f,contactResponse);
        wheel.springLength=rf::clamp(length,minLength,maxLength);
        wheel.compression=wheel.grounded?std::max(0.f,rest-length):0.f;
        wheel.contact=wheel.mount-up*(wheel.springLength+radius);
        wheel.normalLoad=0;
        if (wheel.grounded) {
            wheel.contact=samplePoint;
            wheel.normal=patch.normal;
            wheel.surface=patch.material;
            const V3 velocity=state.velocity+rf::cross(state.angularVelocity,wheel.contact-state.position);
            const float travelRate=rf::dot(velocity,patch.normal);
            const float damper=(travelRate>0.f?1.22f:1.01f)*std::sqrt(spring*cornerMass);
            const float intoStop=std::max(0.f,minLength-length);
            const float bump=intoStop*coil*(2.6f+18.f*intoStop);
            wheel.normalLoad=rf::clamp(spring*(rest-length)-damper*travelRate+bump,0.f,cornerMass*gravity*5.7f);
        }
    }
    for (unsigned i:{0u,2u}) {
        auto& left=wheels[i];
        auto& right=wheels[i+1];
        if (!left.grounded || !right.grounded) continue;
        const float travel=left.compression-right.compression;
        const float transfer=rf::clamp(setup.spring*treadModel.antiRoll*travel,-left.normalLoad,right.normalLoad);
        left.normalLoad+=transfer;
        right.normalLoad-=transfer;
    }
    float totalSlip=0.f,totalHeat=0.f,splash=0.f,dirt=0.f;
    const float heavyBraking=smoothStep(.34f,.86f,brake);
    const float frontLoad=wheels[0].normalLoad+wheels[1].normalLoad;
    const float rearLoad=wheels[2].normalLoad+wheels[3].normalLoad;
    const float frontRotor=s.upgrades.brakeDiameter[0];
    const float rearRotor=s.upgrades.brakeDiameter[1];
    const float rotorShare=(frontRotor+.001f)/(frontRotor+rearRotor+.002f);
    const float staticBias=std::clamp(.596f+.49f*(s.frontWeight-.50f)+.36f*(rotorShare-.50f),.51f,.72f);
    // Load-sensitive proportioning shares pedal force with the loaded axle.
    // Keep the installed bias through small bumps or a brief loss of contact.
    const float supported=frontLoad+rearLoad;
    const float loadBias=rf::clamp(frontLoad/std::max(1.f,supported)+.054f,staticBias-.035f,.81f);
    const float frontBias=rf::mix(staticBias,loadBias,.76f*heavyBraking*smoothStep(.30f,.84f,supported/(mass*gravity)));
    // Keep fine control at small pedal inputs during a slide. Bring the
    // extra hydraulic assistance in progressively with pedal travel.
    const float gain=rf::mix(1.f,service_brakes::torqueGain,smoothStep(.20f,.82f,brake));
    const float brakeEffort=gain*1.69f*brake*setup.brakeTorque*(1.f+.29f*heavyBraking);
    // The parking brake develops a mechanical torque. Low grip makes it
    // easier to lock the rear wheels without increasing the lever force.
    const float rearStaticLoad=mass*gravity*(1.f-s.frontWeight)*.5f;
    const float rearOuterLoad=rearStaticLoad+.145f*mass*gravity;
    const float parkingEffort=parkingBrake_*rearOuterLoad*s.radius(false)*(1.29f*s.grip);
    // Both pedals at a standstill allow a sufficiently powerful 2WD car to
    // hold the free axle with its service brakes and spin the driven tires.
    const bool rearDrive=s.frontDrive<.07f;
    const float axleLoad=mass*gravity*(rearDrive?1.f-s.frontWeight:s.frontWeight)*.5f;
    const float tireBreakaway=axleLoad*s.radius(!rearDrive)*setup.grip;
    const float wheelTorque=.44f*setup.torque*driveRatio()*healthPower();
    const float burnout=burnoutIntent && gear==1 && (rearDrive || s.frontDrive>.93f) && wheelTorque>1.16f*tireBreakaway?
        smoothStep(.79f,.95f,throttle)*smoothStep(.80f,.95f,brake)*(1.f-smoothStep(.95f,2.4f,speed))*
        (1.f-smoothStep(.05f,.25f,parkingBrake_)):0.f;
    const float driveDirection=gear<0?-1.f:1.f;
    const bool tractionActive=throttle>.06f && motorTorque_*driveDirection>0.f;
    const float roadControl=smoothStep(13.f,30.f,speed)*(1.f-parkingBrake_)*(1.f-driftBlend)*(1.f-burnout);
    const float axleControl=roadControl*(1.f-smoothStep(.025f,.30f,std::abs(keySteering_)));
    std::array<float,4> tractionTorque{-1.f,-1.f,-1.f,-1.f};
    for (unsigned i=0;i<wheels.size();++i) {
        auto& wheel=wheels[i];
        const bool front=i<2;
        const float tireRate=treadModel.verticalRate*s.tread(front)/.265f;
        wheel.deflection=rf::clamp(wheel.normalLoad/tireRate,0.f,.042f);
        wheel.springLength+=wheel.deflection;
        if (!tractionActive || !wheel.grounded || wheel.gripLimit<=0.f ||
            (front?s.frontDrive:1.f-s.frontDrive)<=0.f) continue;
        const float poweredSlide=front?0.f:driftBlend*(.56f+.44f*overdrive);
        const auto& surface=wheel.surface;
        const float spin=rf::clamp((wheel.slipRatio*driveDirection/surface.peakRatio-.73f-poweredSlide*2.8f)*.62f);
        const float turning=rf::clamp(std::abs(wheel.slipAngle)/(surface.peakAngle*1.16f));
        const float reserve=std::sqrt(1.f-(.81f-.47f*poweredSlide)*turning*turning);
        const float radius=s.radius(front)-wheel.deflection*.36f;
        // Preserve lateral authority under power before the driven tires break free.
        const float film=smoothStep(.00015f,.0015f,surface.waterDepth);
        const float margin=roadControl*(.10f+.10f*film+(.05f+.095f*film)*turning);
        tractionTorque[i]=wheel.normalLoad*wheel.gripLimit*radius*reserve*(1.08f-margin+.34f*poweredSlide-.64f*spin);
    }
    for (unsigned i=0;i<wheels.size();++i) {
        auto& wheel=wheels[i];
        const bool front=i<2;
        const float driveSplit=(front?s.frontDrive:1.f-s.frontDrive)*.5f;
        const auto& surface=wheel.surface;
        const bool missing=missingWheel(i);
        const float radius=s.radius(front)-wheel.deflection*.36f;
        float drive=missing?0.f:motorTorque_*driveSplit*(front?1.f:1.f-parkingBrake_);
        if (drive*driveDirection>0.f) drive*=1.f-stability*(.68f-.43f*driftBlend);
        if (tractionTorque[i]>=0.f && drive*driveDirection>0.f) {
            const float own=tractionTorque[i],opposite=tractionTorque[i^1u];
            // Unequal grip and wheel loads let one side deliver more drive
            // than the other. Keep both sides within the weaker contact's
            // budget when applying power with the rack centred.
            const float torque=opposite>=0.f && wheels[i^1u].normalLoad>70.f?
                rf::mix(own,std::min(own,opposite),axleControl):own;
            drive=driveDirection*rf::mix(std::min(std::abs(drive),torque),std::abs(drive),burnout);
        }
        const float inertia=.82f+radius*radius*10.f*(s.tread(front)/.275f);
        if (burnout>0.f && drive>0.f) {
            // At a standstill the normal clutch coupling is weak, so enforce
            // the gear's redline directly on the spinning wheels.
            const float rpmPerOmega=driveRatio()*radToRpm;
            const float wheelRpm=wheel.omega*rpmPerOmega;
            drive*=1.f-smoothStep(s.redline*.91f,s.redline*1.035f,wheelRpm);
            const float headroom=s.redline*1.035f/rpmPerOmega-wheel.omega;
            drive=std::min(drive,std::max(0.f,headroom)*inertia/dt);
        }
        const float fade=1.f-.12f*smoothStep(.77f,1.55f,wheel.brakeHeat);
        const float brakeShare=rf::mix(front?frontBias:1.f-frontBias,front==rearDrive?.965f:.035f,burnout);
        const bool paved=surface.surface==Surface::Asphalt || surface.surface==Surface::Concrete ||
            surface.surface==Surface::Wet || surface.surface==Surface::WetConcrete;
        const float wetBrake=paved?smoothStep(.00004f,.00092f,surface.waterDepth)*(1.f-burnout)*(1.f-parkingBrake_):0.f;
        const float rawBrake=missing?0.f:brakeEffort*brakeShare*fade*(1.f+service_brakes::wetTorqueGain*wetBrake);
        const float parkingTorque=front || missing?0.f:parkingEffort;
        wheel.parkingBrakeTorque=parkingTorque;
        float slipMagnitude=0.f;
        if (!wheel.grounded) {
            wheel.omega+=(drive-wheel.omega*.13f)*dt/inertia;
            wheel.brakeTorque=rawBrake+parkingTorque;
            wheel.omega=approach(wheel.omega,0.f,wheel.brakeTorque/inertia,dt);
            wheel.slip=wheel.skid=wheel.slipRatio=wheel.slipAngle=wheel.gripUsed=wheel.gripLimit=0;
            wheel.brakePressure=1.f;
            wheel.groundSpeed=wheel.absRelease=0.f;
            wheel.longitudinalForce=wheel.lateralForce=wheel.lateralSpeed=wheel.longitudinalSlipSpeed=0.f;
            wheel.hydroplaning=approach(wheel.hydroplaning,0.f,12.f,dt);
            wheel.rutRumble=0.f;
        } else {
            const V3 normal=wheel.normal;
            world.forceAt(body,normal*wheel.normalLoad,wheel.contact);
            const V3 projected=fwd*std::cos(wheel.steer)+side*std::sin(wheel.steer);
            const V3 forward=rf::normalized(projected-normal*rf::dot(projected,normal));
            const V3 lateral=rf::normalized(rf::cross(normal,forward));
            const V3 velocity=state.velocity+rf::cross(state.angularVelocity,wheel.contact-state.position);
            const float lon=rf::dot(velocity,forward), lat=rf::dot(velocity,lateral);
            const float idealLoad=s.mass*gravity*.25f*(s.tread(front)/.265f);
            const float relativeLoad=wheel.normalLoad/std::max(1.f,idealLoad);
            const float sensitivity=rf::clamp(1.f-.135f*(relativeLoad-1.f)/(1.f+.40f*relativeLoad),.75f,1.10f);
            float terrainGrip=1.f;
            if (surface.loose>.4f)
                terrainGrip=.98f;
            const float thermalGrip=.94f+.068f*rf::clamp(wheel.temperature/.55f)-.16f*rf::clamp((wheel.temperature-.76f)*2.1f);
            const float longitudinalSpeed=std::abs(lon);
            const float contactSpeed=std::hypot(lon,lat);
            const float drainage=treadModel.drainage*(1.f-.63f*damage.tires[i]);
            // The pressure-speed relation sets the scale. Water depth and tread determine how much of the patch floats.
            const float planing=tireAquaplaning(surface.waterDepth,contactSpeed,drainage,relativeLoad);
            wheel.hydroplaning=approach(wheel.hydroplaning,planing,planing>wheel.hydroplaning?17.f:10.f,dt);
            const bool wet=surface.surface==Surface::Wet || surface.surface==Surface::WetConcrete || surface.waterDepth>.0006f;
            // The surface already accounts for wet friction. Scale the additional
            // speed loss with film depth so a damp patch cannot cause a grip step.
            const float film=smoothStep(.00015f,.0017f,surface.waterDepth);
            const float tireHealth=tread::grip(damage.tires[i],wet);
            const float waterGrip=(1.f-.032f*film*rf::clamp((contactSpeed-17.f)/36.f)-.43f*wheel.hydroplaning)*
                (wet?setup.rainGrip:1.f);
            const float soilTarget=surface.loose*rf::clamp(longitudinalSpeed*.24f)*(1.f-.49f*surface.compaction);
            wheel.soil=approach(wheel.soil,soilTarget,soilTarget>wheel.soil?1.9f:.44f+longitudinalSpeed*.045f,dt);
            const float carriedDirt=1.f-.073f*wheel.soil*(1.f-surface.loose);
            wheel.gripLimit=surface.grip*setup.grip*terrainGrip*sensitivity*tireHealth*thermalGrip*waterGrip*carriedDirt;
            const float limit=wheel.normalLoad*wheel.gripLimit;
            const float slipSpeed=tireSlipReference(lon);
            const float targetAngle=std::atan2(lat,slipSpeed);
            const float relaxation=rf::clamp((longitudinalSpeed+4.f)*dt/(front?.38f:.45f));
            if (wheel.slipAngle*targetAngle<=0.f) wheel.slipAngle=0.f;
            wheel.slipAngle=rf::mix(wheel.slipAngle,targetAngle,speed<2.1f?1.f:relaxation);
            // Build cornering force earlier on pavement, especially at the rear
            // in rain. Retain the original breakaway for deliberate drifts.
            const float fast=smoothStep(20.f,51.f,contactSpeed)*(1.f-driftBlend)*(1.f-parkingBrake_);
            const float response=wet?(front?1.00f:.99f)-fast*(front?.044f:.079f):
                1.08f-fast*(front?.028f:.052f);
            const float peakAngle=surface.peakAngle*(paved?rf::mix(response,1.14f,driftBlend):1.14f);
            const float lateralSlip=std::tan(wheel.slipAngle)/std::tan(peakAngle);
            const float inverseLongitudinalPeak=1.f/(slipSpeed*surface.peakRatio);
            const float ratio=(wheel.omega*radius-lon)/slipSpeed;
            const float sliding=std::hypot(ratio/surface.peakRatio,lateralSlip);
            const float brakingSlip=-ratio*std::copysign(1.f,lon);
            const float locked=smoothStep(.28f,.83f,brakingSlip)*smoothStep(2.f,8.f,longitudinalSpeed);
            const float detachedTread=std::max(locked,smoothStep(1.7f,4.2f,sliding));
            // Rolling rubber builds cornering force through carcass deflection.
            // A locked or broadly sliding patch opposes its local slip velocity.
            const float sideways=rf::mix(-lateralSlip,-lat*inverseLongitudinalPeak,detachedTread);
            const float available=limit*tireSlidingRetention(sliding,surface.slidingGrip,front);
            const float bite=paved && brakingSlip>0.f && rawBrake>0.f?
                heavyBraking*(1.f-wheel.hydroplaning)*(1.f-burnout):0.f;
            const float wetAssist=rawBrake>0.f && brakingSlip>0.f?
                wetBrake*smoothStep(.08f,.64f,brake)*(1.f-wheel.hydroplaning)*(1.f-locked):0.f;
            const float alongGrip=(1.f-.09f*wheel.hydroplaning)*
                (rf::mix(1.f,service_brakes::peakBite,bite)+wetAssist*service_brakes::wetBiteGain);
            const float roadBite=paved?fast*(wet?.060f:.025f)*(front?1.f:1.26f):0.f;
            const float acrossGrip=.99f+roadBite-.04f*surface.loose-.18f*wheel.hydroplaning;
            const TireContact tire{available*alongGrip,available*acrossGrip,sideways};
            const bool absActive=longitudinalSpeed>2.8f && brake>.065f;
            const float lock=brakingSlip/surface.peakRatio;
            if (absActive && lock>(wet?1.07f:1.16f))
                wheel.brakePressure=approach(wheel.brakePressure,.17f,17.f,dt);
            else
                wheel.brakePressure=approach(wheel.brakePressure,1.f,9.f,dt);
            // Control service brake torque near the grip peak. Lateral load
            // already occupies part of the same friction budget.
            const float slipDemand=rf::mix(1.16f,.93f,smoothStep(.34f,1.1f,std::abs(lateralSlip)));
            const float gripTorque=tire.longitudinalForce(slipDemand)*radius+
                inertia*std::min(12.f,gravity*wheel.gripLimit)*brake/radius;
            const float pedalTorque=absActive?std::min(rawBrake,gripTorque)*wheel.brakePressure:rawBrake;
            const bool outside=(i%2==0)==(yawCorrection>0.f);
            const float stabilityTorque=front && outside?limit*radius*.46f*std::abs(yawCorrection)*(1.f-.60f*parkingBrake_):0.f;
            const float braking=pedalTorque+parkingTorque+stabilityTorque;
            wheel.groundSpeed=lon;
            wheel.brakeTorque=braking;
            wheel.absRelease=absActive?rf::clamp(1.f-pedalTorque/std::max(1.f,rawBrake)):0.f;
            const float dtOverInertia=dt/inertia;
            const float omega=tire.solveRotation(wheel.omega+drive*dtOverInertia,lon,radius,
                inverseLongitudinalPeak,dtOverInertia,braking);
            wheel.omega=omega;
            const float longDemand=(omega*radius-lon)*inverseLongitudinalPeak;
            const float scale=tireBrushScale(longDemand,tire.lateralDemand);
            const float plowing=.018f*surface.loose*(1.f-surface.compaction)*rf::clamp(longitudinalSpeed*.20f);
            const float rolling=(surface.rolling+plowing)*setup.rolling*wheel.normalLoad*rf::clamp(lon,-1.f,1.f);
            const float waterDrag=std::min(wheel.normalLoad*.20f,68.f*s.tread(front)*surface.waterDepth*contactSpeed*contactSpeed);
            const V3 waterResistance=(forward*lon+lateral*lat)*(waterDrag/std::max(.25f,contactSpeed));
            wheel.longitudinalForce=longDemand*tire.longitudinalLimit*scale;
            wheel.lateralForce=tire.lateralDemand*tire.lateralLimit*scale;
            wheel.lateralSpeed=lat;
            wheel.longitudinalSlipSpeed=omega*radius-lon;
            world.forceAt(body,forward*(wheel.longitudinalForce-rolling)+lateral*wheel.lateralForce-waterResistance,wheel.contact);
            if (!missing) damage.tires[i]=rf::clamp(damage.tires[i]+tread::loss(wheel,idealLoad,dt));
            wheel.slipRatio=wheel.longitudinalSlipSpeed/slipSpeed;
            wheel.slip=std::abs(wheel.slipRatio);
            wheel.gripUsed=limit>1.f?rf::clamp(std::hypot(wheel.longitudinalForce,wheel.lateralForce)/limit):0.f;
            slipMagnitude=std::hypot(wheel.slip/surface.peakRatio,lateralSlip);
            wheel.skid=rf::clamp((slipMagnitude-.75f)*.54f)*rf::clamp((speed+std::abs(lat))/8.f);
            wheel.rutRumble=surface.roughness*rf::clamp(speed/24.f)*rf::clamp(.22f+std::abs(rf::dot(velocity,normal))*.76f);
            splash+=rf::clamp(surface.waterDepth*440.f)*rf::clamp(speed*.053f);
            dirt+=surface.loose*(1.f-.61f*surface.compaction)*rf::clamp((speed*.026f+wheel.skid*.54f));
        }
        updateTreadSmoke(wheel,missing?0.f:slipMagnitude,s.tread(front),dt);
        wheel.temperature=rf::clamp(wheel.temperature+(wheel.skid*.084f+wheel.gripUsed*.022f+speed*.00032f-
             (wheel.temperature-.25f)*(surface.loose>.4f?.072f:.051f))*dt,.22f,1.14f);
        const float brakeEnergy=std::max(0.f,wheel.brakeTorque-wheel.parkingBrakeTorque)*std::abs(wheel.omega);
        wheel.brakeHeat=rf::clamp(wheel.brakeHeat+dt*(brakeEnergy/(370000.f*setup.brakeHeatCapacity)-
            wheel.brakeHeat*(.092f+.0023f*speed)),0.f,1.8f);
        totalSlip+=wheel.skid;
        totalHeat+=wheel.temperature;
        wheel.omega=rf::clamp(wheel.omega,-410.f,550.f);
        wheel.angle=std::remainder(wheel.angle+wheel.omega*dt,rf::pi*2.f);
    }
    wheelSlip=totalSlip*.25f;
    tireHeat=totalHeat*.25f;
    bodyWetness=rf::clamp(bodyWetness+(splash*.16f-.054f*bodyWetness)*dt);
    bodyDirt=rf::clamp(bodyDirt+(dirt*.085f-splash*.067f*bodyDirt)*dt);
}
void Vehicle::underbody(jsd::PhysicsWorld& world,const TerrainSurface& track,const Mat4& basis,V3 up) {
    const auto& s=spec();
    const bool inverted=up.y<0.f;
    const float underside=inverted?s.halfHeight:-s.halfHeight;
    bool touching=false;
    groundStrike=groundScrape={};
    bottoming=0.f;
    for (float x : {-.43f,.43f}) {
        for (float z : {-.44f,.44f}) {
            V3 local{x*s.width,underside,z*s.length-s.massCenter()};
            const V3 point=rf::transformPoint(basis,local);
            const float penetration=track.elevationAt(point)-point.y;
            if (penetration<0)
                continue;
            const V3 normal=track.ground(point.x,point.z,true).normal;
            const V3 velocity=state.velocity+rf::cross(state.angularVelocity,point-state.position);
            const float vn=rf::dot(velocity,normal);
            const float reaction=rf::clamp(penetration*185000.f-vn*9800.f,0.f,s.mass*gravity*4.5f);
            const V3 sliding=velocity-normal*vn;
            const float slideSpeed=rf::length(sliding);
            const V3 friction=sliding*(-std::min(2050.f,reaction*.32f/std::max(.7f,slideSpeed)));
            world.forceAt(body,normal*reaction+friction,point);
            bottoming=std::max(bottoming,rf::clamp((penetration*12.f-vn*.08f)*slideSpeed*.065f));
            if (reaction<s.mass*.35f) continue;
            // The broad handling box reaches beyond the cabin. For an
            // inverted car, test the roof sample itself and recompute
            // its velocity, including roll. A high corner can be clear
            // of a bank even while the proxy is sliding on the ground.
            V3 hit=point,axis=normal,shear=sliding;
            float closing=-vn;
            if (inverted) {
                local={x*s.width*.72f,s.height-s.ride-.035f,z*s.length*.36f-s.massCenter()};
                hit=rf::transformPoint(basis,local);
                if (track.elevationAt(hit)<hit.y) continue;
                axis=track.ground(hit.x,hit.z,true).normal;
                const auto speedAtRoof=state.velocity+rf::cross(state.angularVelocity,hit-state.position);
                closing=-rf::dot(speedAtRoof,axis);
                shear=speedAtRoof+axis*closing;
            }
            touching=true;
            const float impactSpeed=closing-(inverted?0.f:1.75f);
            if (!chassisOnGround_ && impactSpeed>std::max(inverted?3.7f:5.2f,groundStrike.speed))
                groundStrike={hit,axis,shear,local,impactSpeed};
            const float slip=rf::length(shear);
            if ((inverted || up.y<.56f) && slip>std::max(3.2f,groundScrape.speed))
                groundScrape={hit,axis,shear,local,slip};
        }
    }
    chassisOnGround_=touching;
}

} // namespace relay
