#include "vehicle.hpp"
#include "vehicle/calibration.hpp"

#include <algorithm>
#include <cmath>

namespace relay {

using namespace vehicle_detail;

namespace {
float highwaySteering(float speed) { return smoothStep(27.f,44.f,speed); }

// Keep the rack usable on a damaged car, even while the engine is out.
// The tire model separately handles contact forces, grip and lost wheels.
float steeringImpairment(const Damage& damage) {
    const float front=std::max(damage.tires[0],damage.tires[1]);
    const float rear=std::max(damage.tires[2],damage.tires[3]);
    const float corner=(damage.detached&wheelCrashParts)?.19f:0.f;
    return rf::clamp(.36f*damage.body+.32f*std::abs(damage.alignment)+.16f*damage.engine+
                     .22f*front+.07f*rear+.08f*damage.aero+corner);
}
float lockFraction(float impairment) { return 1.f-.49f*impairment; }
}

float steeringFromStick(float stick) {
    const float travel=rf::clamp((std::abs(stick)-.10f)/.90f);
    return std::copysign(travel*rf::mix(.64f,1.f,travel),stick);
}

Vehicle::Vehicle(jsd::PhysicsWorld& world,CarClass car,Tune tune,Color livery,float liters)
    : model(car),setup(setupFor(carSpec(car),tune)),color(livery),fuel(rf::clamp(liters,0,carSpec(car).tank)),
      rpm(carSpec(car).idle),nitrousKg(setup.nitrousCapacity) {
    const auto& s=spec();
    jsd::BodySettings shape;
    shape.position={0,6,0};
    shape.halfExtent={s.width*.474f,s.halfHeight,s.length*.460f};
    shape.mass=s.operatingMass(fuel);
    shape.friction=.32f;
    shape.restitution=.12f;
    shape.continuous=true;
    shape.linearDampingPerSecond=.004f;
    shape.angularDampingPerSecond=.18f;
    shape.maxAngularSpeedRadPerSecond=24;
    body=world.box(shape);
    state=previous=world.state(body);
}
V3 Vehicle::localWheel(unsigned i) const { return spec().wheelMount(i); }

void Vehicle::place(jsd::PhysicsWorld& world,const Track& track,float s,float offset) {
    place(world,track.lane(s,offset),track.at(s).tangent);
}
void Vehicle::place(jsd::PhysicsWorld& world,V3 ground,V3 forward) {
    const float yaw=std::atan2(forward.x,forward.z);
    const Quat rotation{0,std::sin(yaw*.5f),0,std::cos(yaw*.5f)};
    world.clearForces(body);
    // Keep the physics safety gap under the chassis, not under the tyres.
    const float placedHeight=spec().ride+setup.rideOffset+.025f;
    world.teleport(body,ground+V3{0,placedHeight,0},rotation,true);
    previous=state=world.state(body);
    const auto oldWheels=wheels;
    wheels={};
    const auto transform=rf::compose(state.position,rotation);
    for (unsigned i=0;i<wheels.size();++i) {
        wheels[i].mount=rf::transformPoint(transform,localWheel(i));
        const float radius=spec().radius(i<2);
        wheels[i].springLength=placedHeight+wheelMountHeight-radius;
        wheels[i].contact=wheels[i].mount-V3{0,wheels[i].springLength+radius,0};
        wheels[i].temperature=oldWheels[i].temperature;
        wheels[i].brakeHeat=oldWheels[i].brakeHeat;
        wheels[i].soil=oldWheels[i].soil;
    }
    previousWheels_=wheels;
    wheelTick_=0.f;
    rpm=spec().idle;
    throttle=brake=steering=keySteering_=speed=shiftTimer=wheelSlip=0;
    parkingBrake_=0.f;
    downforce=spoilerDeployment=bottoming=0;
    sideslip=driftBlend=overdrive=stability=nitrousFlow=superchargerPressureBar=0;
    spoilerRaised_=false;
    parkingHold_=false;
    chassisOnGround_=false;
    endScrape();
    course_={};
    groundStrike=groundScrape={};
    gear=1;
    pendingShift_=0;
}
void Vehicle::restoreMotion(jsd::PhysicsWorld& world,const jsd::BodyState& saved) {
    world.clearForces(body);
    world.teleport(body,saved.position,rf::normalize(saved.rotation),true);
    world.velocity(body,saved.velocity);
    world.angularVelocity(body,saved.angularVelocity);
    previous=state=world.state(body);
    chassisOnGround_=false;
    endScrape();
    course_={};
    groundStrike=groundScrape={};
    speed=rf::length(state.velocity);
    const auto transform=rf::compose(state.position,state.rotation);
    for (unsigned i=0;i<wheels.size();++i) {
        wheels[i].mount=rf::transformPoint(transform,localWheel(i));
        wheels[i].contact=wheels[i].mount-rf::transformVector(transform,{0,wheels[i].springLength+spec().radius(i<2),0});
    }
    previousWheels_=wheels;
}
void Vehicle::setAutomatic(bool enabled) { automatic=enabled || spec().electric; pendingShift_=0; }
void Vehicle::applyTune(Tune tune) {
    const bool hadBottle=hasNitrous();
    setup=setupFor(spec(),tune);
    nitrousKg=hadBottle?std::min(nitrousKg,setup.nitrousCapacity):setup.nitrousCapacity;
    nitrousFlow=overdrive=0.f;
    superchargerPressureBar=std::min(superchargerPressureBar,setup.superchargerBoostBar);
}
void Vehicle::shift(int direction) { if (!automatic) pendingShift_=direction; }
float Vehicle::longitudinalSpeed() const { return rf::dot(state.velocity,axis(rf::compose({},state.rotation),{0,0,1})); }
float Vehicle::steerRange() const {
    return steeringLimit(std::hypot(state.velocity.x,state.velocity.z));
}
float Vehicle::steeringBias() const {
    // At highway speeds a fixed alignment error can exceed the entire
    // available steering range. Leave room to correct it in either direction.
    if (damage.alignment==0.f) return 0.f;
    return rf::clamp(damage.alignment,-1.f,1.f)*std::min(.063f,.32f*steerRange());
}
float Vehicle::steeringLimit(float speedMps) const {
    const float absoluteSpeed=std::abs(speedMps);
    const auto& s=spec();
    const float rackLock=s.steeringLockDegrees*rf::pi/180.f;
    const float movingLimit=s.wheelbase*(.0046f+5.18f/std::pow(12.f+absoluteSpeed,1.57f));
    const float weight=s.operatingMass(fuel)*gravity;
    const float aeroLoad=rf::clamp(1.f+downforce/weight,.78f,1.8f);
    const float speedSquared=std::max(144.f,absoluteSpeed*absoluteSpeed);
    // At road speed, cap the requested turn radius by available lateral acceleration.
    const float adhesion=std::atan(s.wheelbase*gravity*setup.grip*aeroLoad*.966f/speedSquared);
    const float limit=rf::mix(movingLimit,std::min(movingLimit,adhesion),highwaySteering(absoluteSpeed));
    const float speedRatio=absoluteSpeed/6.3f;
    const float square=speedRatio*speedRatio;
    const float movingBlend=1.f/(1.f+square*square);
    // Retain more of the mechanical lock below city speeds without changing highway response.
    const float parkingAssist=.77f*(1.f-smoothStep(4.2f,14.8f,absoluteSpeed));
    return rf::mix(limit,rackLock,rf::mix(movingBlend,1.f,parkingAssist))*lockFraction(steeringImpairment(damage));
}
float Vehicle::engineDistress() const {
    if (damage.wrecked()) return 1.f;
    // A crushed chassis also impairs the engine's cooling and mountings.
    // Blend toward shutdown near structural failure, even with an intact motor.
    const float motor=rf::clamp(damage.engine/.98f);
    const float crush=rf::clamp(damage.body/.995f);
    const float structure=std::max(crush*(.12f+.26f*crush),smoothStep(.80f,1.f,crush));
    return motor+(1.f-motor)*structure;
}
float Vehicle::healthPower() const {
    const float distress=engineDistress();
    return (1.f-distress)*(1.f+.18f*distress);
}
float Vehicle::engineLoad() const {
    const float ratio=driveRatio();
    return ratio==0.f?0.f:rf::clamp(motorTorque_/(ratio*.88f*setup.torque),-1.f,1.f);
}
float Damage::condition() const {
    if (wrecked()) return 0.f;
    const float tire=*std::max_element(tires.begin(),tires.end());
    const float axle=(detached&wheelCrashParts)?.90f:.70f*std::abs(alignment);
    return rf::clamp(1.f-std::max({body,engine,aero*.74f,tire*.62f,axle}));
}
float Vehicle::condition() const { return damage.condition(); }
float Vehicle::driveRatio() const {
    const auto& s=spec();
    const int selected=std::min(gear,s.gearCount);
    return (selected<0?-s.reverseRatio:selected==0?0.f:s.gears[unsigned(selected-1)])*setup.finalDrive;
}
Mat4 Vehicle::pose(float alpha) const {
    return rf::compose(rf::mix(previous.position,state.position,alpha),rf::slerp(previous.rotation,state.rotation,alpha));
}
std::array<Wheel,4> Vehicle::interpolatedWheels(float alpha) const {
    auto pose=wheels;
    if (alpha>=1.f) return pose;
    const float t=rf::clamp(alpha);
    for (unsigned i=0;i<pose.size();++i) {
        auto& wheel=pose[i];
        const auto& old=previousWheels_[i];
        wheel.springLength=rf::mix(old.springLength,wheel.springLength,t);
        wheel.steer=rf::mix(old.steer,wheel.steer,t);
        wheel.deflection=rf::mix(old.deflection,wheel.deflection,t);
        if (old.grounded && wheel.grounded) {
            wheel.normal=rf::normalized(rf::mix(old.normal,wheel.normal,t));
            wheel.contact=rf::mix(old.contact,wheel.contact,t);
        }
        wheel.contactBlend=rf::mix(old.contactBlend,wheel.contactBlend,t);
        // Use the signed step so wrapped angles still rotate correctly above half a turn per tick.
        wheel.angle-=(1.f-t)*wheel.omega*wheelTick_;
    }
    return pose;
}
std::array<Wheel,4> Vehicle::renderWheels(float alpha,const Mat4& chassis) const {
    // The suspension was solved before the rigid-body step. Project only
    // supported hubs onto that local road plane at the actual render pose.
    // Avoid a second terrain query per wheel and never feed this back into
    // grip, travel limits, or chassis motion.
    auto result=interpolatedWheels(alpha);
    const auto up=axis(chassis,{0,1,0});
    const auto& car=spec();
    for (unsigned i=0;i<result.size();++i) {
        auto& wheel=result[i];
        if (!wheel.grounded || missingWheel(i)) continue;
        const float cosine=rf::dot(up,wheel.normal);
        if (cosine<.3f || wheel.normal.y<.34f) continue;
        wheel.mount=rf::transformPoint(chassis,car.wheelMount(i));
        const float radius=car.radius(i<2);
        const float length=(rf::dot(wheel.mount-wheel.contact,wheel.normal)-radius)/cosine;
        const float rest=car.ride+setup.rideOffset+wheelMountHeight-radius;
        if (length>rest+car.reboundTravel()) {
            // A jump can start in the step immediately after the contact sample.
            wheel.grounded=false;
            wheel.springLength=rest+car.reboundTravel();
            wheel.deflection=0.f;
            continue;
        }
        wheel.springLength=std::max(std::max(.039f,rest-car.bumpTravel()),length)+wheel.deflection/cosine;
    }
    return result;
}
void Vehicle::drivetrain(const Control& input,float dt) {
    const auto& s=spec();
    // A resumed session may predate a change in the model's gear count.
    gear=std::clamp(gear,-1,s.gearCount);
    nitrousFlow=0.f;
    const float longSpeed=longitudinalSpeed();
    const float frontOmega=(wheels[0].omega+wheels[1].omega)*.5f;
    const float rearOmega=(wheels[2].omega+wheels[3].omega)*.5f;
    // Disengaging the rear drive during a handbrake turn lets the rear tires
    // lock without dragging the engine or the front axle to their speed.
    const float driveEngagement=1.f-parkingBrake_*(1.f-s.frontDrive);
    const float drivenOmega=(frontOmega*s.frontDrive+rearOmega*(1.f-s.frontDrive)*(1.f-parkingBrake_))/
        std::max(.08f,driveEngagement);
    const float wheelRadius=rf::mix(s.radius(false),s.radius(true),s.frontDrive);
    const bool stopped=std::hypot(state.velocity.x,state.velocity.z)<1.9f;
    const float fullThrottleShift=s.stats?std::clamp(s.powerRpm*1.04f,.86f*s.redline,.97f*s.redline):.925f*s.redline;
    const float upshiftRpm=throttle>.55f?fullThrottleShift:.79f*s.redline;
    shiftTimer=std::max(0.f,shiftTimer-dt);
    int selected=gear;
    if (input.reverse && stopped && gear>=0)
        selected=-1;
    else if (!input.reverse && stopped && gear<0)
        selected=1;
    else if (automatic && gear==0 && !input.reverse && shiftTimer==0) {
        // A saved or manually selected neutral gear has no drive ratio. Match
        // a forward gear to road speed before automatic shifting resumes.
        const float roadRpm=std::abs(longSpeed)/wheelRadius*setup.finalDrive*radToRpm;
        selected=1;
        while (selected<s.gearCount && roadRpm*s.gears[unsigned(selected-1)]>upshiftRpm)
            ++selected;
    } else if (automatic && gear>0 && shiftTimer==0) {
        const float roadRpm=std::abs(longSpeed/wheelRadius*driveRatio()*radToRpm);
        const float downshiftRpm=s.redline*(throttle>.55f?.49f:.36f);
        if (gear<s.gearCount) {
            const float nextRpm=roadRpm*s.gears[unsigned(gear)]/s.gears[unsigned(gear-1)];
            // Driven wheels can reach the limiter on wet pavement while road
            // speed is still below the usual shift point. Upshift if the next
            // ratio can pull at that speed without immediately shifting back.
            if (roadRpm>upshiftRpm || (rpm>=s.redline*.985f && nextRpm>downshiftRpm+s.redline*.06f))
                selected=gear+1;
        }
        if (selected==gear && gear>1 && roadRpm<downshiftRpm) {
            const float lowerRpm=roadRpm*s.gears[unsigned(gear-2)]/s.gears[unsigned(gear-1)];
            if (lowerRpm<s.redline*.82f)
                selected=gear-1;
        }
    } else if (!automatic && gear>=0 && pendingShift_ && shiftTimer==0) {
        selected=std::clamp(gear+pendingShift_,0,s.gearCount);
        pendingShift_=0;
    }
    if (selected!=gear) {
        gear=selected;
        shiftTimer=gear<0?.075f:setup.shiftSeconds;
    }
    const float ratio=driveRatio();
    if (s.electric) {
        const float shaftSpeed=std::abs(drivenOmega*ratio);
        rpm=rf::mix(rpm,std::min(shaftSpeed*radToRpm,s.redline*1.04f),1.f-std::exp(-dt*25.f));
        const float limit=gear<0?9.f:s.upgrades.speedLimit;
        const float governor=limit>0.f?1.f-smoothStep(limit-1.6f,limit,std::abs(longSpeed)):1.f;
        const float limiter=s.stats?1.f-smoothStep(s.redline,s.redline*1.015f,shaftSpeed*radToRpm):1.f;
        const float maxPower=tunedPowerKw(s,setup)*1000.f;
        const float maxTorque=std::min(setup.torque,maxPower/std::max(1.f,shaftSpeed));
        const float available=smoothStep(0.f,s.tank*.034f,fuel);
        const float motor=disabled()?0.f:maxTorque*throttle*healthPower()*governor*limiter*available;
        const auto rollingAxle=[&](unsigned wheel) {
            return std::min(wheels[wheel].brakePressure,wheels[wheel+1].brakePressure);
        };
        const float brakeGrip=rf::mix(rollingAxle(2)*(1.f-parkingBrake_),rollingAxle(0),s.frontDrive);
        const float recuperation=brakeGrip*(1.f-smoothStep(.01f,.22f,throttle))*
            smoothStep(1.8f,6.f,std::abs(longSpeed))*(1.f-smoothStep(.92f,1.f,fuel/s.tank));
        const float regen=disabled() || ratio==0.f?0.f:
            std::min(132.f,72000.f/std::max(1.f,shaftSpeed))*recuperation;
        motorTorque_=motor*ratio*.88f-std::copysign(regen*std::abs(ratio),longSpeed);
        const float electricalWatts=420.f+(motor*setup.consumption/.91f-regen*.72f)*shaftSpeed;
        fuel=rf::clamp(fuel-electricalWatts*dt/3.6e6f,0.f,s.tank);
        return;
    }
    // Sample the available dose before the governor. Basing headroom on last
    // tick's delivered flow would lock the valve shut at the stock limiter.
    const float fullDose=nitrousFlowKgPerSecond*dt;
    float injection=0.f;
    if (hasNitrous() && nitrousKg>0.f && fullDose>0.f && gear>0 && shiftTimer<=0.f &&
        !disabled() && !input.reverse && input.overdrive>0.f) {
        injection=std::min({overdrive,rf::clamp(input.overdrive),nitrousKg/fullDose})*
            smoothStep(.38f,.69f,throttle);
    }
    // Leave shift points and lower-gear protection intact. Top gear may
    // need the same temporary headroom as the electronic speed governor.
    const float overrun=1.f+.05f*injection*smoothStep(20.f,40.f,longSpeed);
    const float redline=gear==s.gearCount?s.redline*overrun:s.redline;
    const float coupled=std::clamp(std::abs(drivenOmega*ratio)*radToRpm,s.idle,redline*1.04f);
    const float freeRpm=s.idle+throttle*(s.redline*.94f-s.idle);
    const float clutch=gear==0?0.f:driveEngagement*rf::clamp((std::abs(longSpeed)+.8f)/6.f);
    const float requested=rf::mix(freeRpm,coupled,clutch);
    rpm+= (requested-rpm)*(1.f-std::exp(-dt*(shiftTimer>0?14.f:21.f)));
    const float r=rf::clamp(rpm/s.redline);
    const float peakPowerTorque=s.powerKw*1000.f*radToRpm/(s.powerRpm*s.torque);
    const float factoryBoost=s.upgrades.superchargerBoostBar;
    float flatTorque=s.torqueRpm;
    if (s.turbo) flatTorque=std::min(2150.f,s.torqueRpm*.65f);
    if (factoryBoost>0.f) flatTorque=std::min(2700.f,s.torqueRpm);
    float pumping=1.f;
    if (s.stats) {
        const auto& stats=*s.stats;
        // A rotor inducts a chamber per shaft revolution. A four-stroke
        // cylinder inducts once per two revolutions.
        const float effectiveCc=float(stats.displacementCc)*(stats.rotors>0?2.f:1.f);
        pumping=std::clamp(.45f+.55f*effectiveCc/3000.f,.55f,1.9f);
        // Ratings include boost. Change the approach to peak torque only.
        if (s.turbo) {
            const float spool=std::clamp(.39f+.18f*stats.turboBoostBar,.40f,.87f);
            flatTorque=rf::mix(s.idle,s.torqueRpm,spool);
        } else if (factoryBoost>0.f) {
            const float airPerRev=2.f*stats.superchargerCc/std::max(1.f,effectiveCc);
            const float onset=std::clamp(.90f-.32f*airPerRev-.04f*float(stats.superchargerLevel),.25f,.85f);
            flatTorque=rf::mix(s.idle,s.torqueRpm,onset);
        }
    }
    const float buildup=rf::clamp((rpm-s.idle)/std::max(100.f,flatTorque-s.idle));
    float curve=rf::mix(s.turbo?.56f:.60f,1.f,buildup*(2.f-buildup));
    if (rpm>s.torqueRpm)
        curve=rf::mix(1.f,rf::clamp(peakPowerTorque,0.f,1.f),rf::clamp((rpm-s.torqueRpm)/std::max(100.f,s.powerRpm-s.torqueRpm)));
    if (rpm>s.powerRpm)
        curve*=1.f-.13f*rf::clamp((rpm-s.powerRpm)/std::max(100.f,s.redline-s.powerRpm));
    // Interpolating torque can otherwise exceed the rated power between
    // the two peaks. Upgrade multipliers and nitrous are applied afterwards.
    if (s.stats) curve=std::min(curve,peakPowerTorque*s.powerRpm/std::max(1.f,rpm));
    const float speedLimit=s.upgrades.speedLimit*overrun;
    const float speedGovernor=speedLimit>0.f && gear>0?1.f-smoothStep(speedLimit-1.6f*overrun,speedLimit,longSpeed):1.f;
    const float limiter=rf::clamp((redline*1.015f-rpm)/(redline*.045f))*speedGovernor;
    const float engineBrake=ratio!=0.f && std::abs(longSpeed)>1.4f ? pumping*(17.f+30.f*r)*(1.f-throttle) : 0.f;
    nitrousFlow=injection*limiter;
    nitrousKg=std::max(0.f,nitrousKg-nitrousFlow*fullDose);
    if (setup.superchargerBoostBar>0.f) {
        const float boostRpm=factoryBoost>0.f?flatTorque:s.powerRpm;
        const float compressorSpeed=rf::mix(.54f,1.f,smoothStep(s.idle,boostRpm,rpm));
        const float target=shiftTimer>0.f || disabled()?0.f:
            setup.superchargerBoostBar*compressorSpeed*smoothStep(.10f,.88f,throttle)*limiter*
            (1.f-.60f*engineDistress());
        superchargerPressureBar=rf::mix(superchargerPressureBar,target,
            rf::dampingWeight(target<superchargerPressureBar?30.f:13.f,dt));
    }
    const float ratedBoostGain=1.f+factoryBoost*superchargerTorquePerBar;
    const float chargeGain=(1.f+superchargerPressureBar*superchargerTorquePerBar)/ratedBoostGain;
    const float response=chargeGain+overdrive*(s.turbo?.10f:.075f)+nitrousFlow*nitrousTorqueBonus;
    const float delivered=disabled()?0.f:setup.torque*curve*throttle*healthPower()*limiter*response;
    const float shiftCut=shiftTimer>0?.12f:1.f;
    motorTorque_=(delivered*shiftCut*ratio-std::copysign(engineBrake*std::abs(ratio),longSpeed))*.88f;
    if (fuel>0) {
        const float watts=delivered*rpm/radToRpm*shiftCut;
        fuel=std::max(0.f,fuel-(.00048f*pumping + watts*1.08e-7f*setup.consumption)*dt);
    }
}
void Vehicle::apply(jsd::PhysicsWorld& world,const TerrainSurface& track,const Control& input,float dt,V3 wind) {
    previousWheels_=wheels;
    wheelTick_=dt;
    const Mat4 basis=rf::compose(state.position,state.rotation);
    const V3 up=axis(basis,{0,1,0});
    speed=rf::length(state.velocity);
    const bool shiftingDirection=(input.reverse && gear>=0) || (!input.reverse && gear<0);
    const float throttleDemand=shiftingDirection||disabled()?0.f:input.throttle;
    // Losing power slows pedal pickup. Lift-off and both brake circuits
    // retain their normal response so the driver can still stop and recover.
    const float pickup=10.2f*(1.f-.62f*engineDistress());
    throttle=rf::mix(throttle,throttleDemand,rf::dampingWeight(throttleDemand<throttle?15.f:pickup,dt));
    const float brakeDemand=rf::clamp(std::max(input.brake,shiftingDirection?input.throttle:0.f));
    const float brakeResponse=rf::mix(8.8f,23.f,smoothStep(.42f,.95f,brakeDemand));
    brake=rf::mix(brake,brakeDemand,rf::dampingWeight(brakeResponse*2.f,dt));
    const float parkingDemand=rf::clamp(input.handbrake);
    parkingBrake_=rf::mix(parkingBrake_,parkingDemand,rf::dampingWeight(parkingDemand>parkingBrake_?23.f:19.f,dt));
    const float correction=controlSteering(input,axis(basis,{0,0,1}),axis(basis,{1,0,0}),up,dt);
    impactFlash=std::max(0.f,impactFlash-dt*1.7f);
    drivetrain(input,dt);
    const bool burnoutIntent=input.throttle>.86f && input.brake>.86f && !input.reverse && input.handbrake<.05f;
    suspension(world,track,correction,dt,burnoutIntent,input.reuseDistantPatch);
    aerodynamics(world,basis,up,dt,wind);
    underbody(world,track,basis,up);

    const float groundSpeed=std::hypot(state.velocity.x,state.velocity.z);
    const bool holding=input.holdAtRest && input.throttle<.045f && !input.reverse &&
        groundSpeed<(parkingHold_?.31f:.139f) && std::abs(state.velocity.y)<.65f;
    parkingHold_=false;
    if (!holding || up.y<.48f) return;
    V3 support{};
    float grip=0.f;
    unsigned contacts=0;
    for (const auto& wheel:wheels) {
        if (!wheel.grounded || wheel.normalLoad<85.f || wheel.normal.y<.52f) continue;
        support+=wheel.normal*wheel.normalLoad;
        grip+=wheel.normalLoad*wheel.gripLimit;
        ++contacts;
    }
    if (contacts<3 || grip<1.f) return;
    const auto normal=rf::normalized(support);
    const V3 down{0,-gravity*spec().operatingMass(fuel),0};
    const V3 incline=down-normal*rf::dot(down,normal);
    if (rf::length(incline)>grip*.85f) return;

    // Apply the available static tire friction against the hill without locking the suspension.
    parkingHold_=true;
    world.velocity(body,normal*rf::dot(state.velocity,normal));
    world.force(body,incline*-1.f);
}

float Vehicle::controlSteering(const Control& input,V3 forward,V3 side,V3 up,float dt) {
    const auto& s=spec();
    const float travel=std::hypot(state.velocity.x,state.velocity.z);
    const float longitudinal=rf::dot(state.velocity,forward);
    const float lateral=rf::dot(state.velocity,side);
    const float yaw=rf::dot(state.angularVelocity,up);
    const float forwardMotion=input.reverse?0.f:smoothStep(2.f,8.f,longitudinal);
    const float highSpeed=smoothStep(13.f,54.f,travel);
    float load=0.f,frontLoad=0.f,frontGrip=0.f,frontReserve=0.f,rearReserve=0.f;
    unsigned contacts=0;
    for (unsigned index=0;index<wheels.size();++index) {
        const auto& wheel=wheels[index];
        if (!wheel.grounded || wheel.normalLoad<70.f) continue;
        load+=wheel.normalLoad;
        const float peak=wheel.normalLoad*wheel.gripLimit;
        const float reserve=std::sqrt(std::max(0.f,peak*peak-wheel.longitudinalForce*wheel.longitudinalForce));
        if (index<2) {
            frontLoad+=wheel.normalLoad;
            frontGrip+=peak;
            frontReserve+=reserve;
        } else rearReserve+=reserve;
        ++contacts;
    }
    const float contact=forwardMotion*smoothStep(.36f,.82f,up.y)*std::min(1.f,float(contacts)*.34f);
    const float slip=std::atan2(lateral,std::max(2.5f,longitudinal));
    sideslip=slip*forwardMotion;
    const float requestedInput=rf::clamp(input.steer,-1.f,1.f);
    // Digital keys get a progressive rack request at speed. Neutral goes straight to the return spring.
    if (input.digitalSteering && requestedInput!=0.f) {
        const float rate=rf::mix(26.f,6.1f,smoothStep(7.f,45.f,travel));
        keySteering_=approach(keySteering_,requestedInput,keySteering_*requestedInput<0.f?rate*1.86f:rate,dt);
    } else {
        keySteering_=requestedInput;
    }
    // Give short corrections more resolution without losing full lock.
    const float steerInput=keySteering_*(1.f-.18f*highSpeed*(1.f-std::abs(keySteering_))*
        (1.f-smoothStep(.045f,.115f,std::abs(slip))));
    const float steeringDemand=smoothStep(.022f,.29f,std::abs(steerInput));
    const float pedal=rf::clamp(input.throttle);
    if (hasNitrous() && nitrousKg>0.f && !disabled()) {
        const float request=rf::clamp(input.overdrive)*contact*smoothStep(.09f,.37f,pedal)*
            (1.f-smoothStep(.15f,.61f,brake))*(1.f-smoothStep(.56f,.90f,engineDistress()));
        overdrive=approach(overdrive,request,request>overdrive?4.8f:7.5f,dt);
    } else {
        overdrive=0.f;
    }
    const float slide=smoothStep(.054f,.25f,std::abs(slip));
    const float driftSpeed=smoothStep(8.f,13.f,longitudinal)*(1.f-.86f*smoothStep(33.f,57.f,travel));
    const float rotate=std::max(parkingBrake_,std::abs(steerInput)*overdrive*pedal);
    const float driftInput=std::max({parkingBrake_,overdrive,steeringDemand});
    const float sustain=slide*smoothStep(.27f,.65f,pedal)*std::max(overdrive,driftBlend*.80f)*driftInput;
    const float intention=contact*driftSpeed*std::max(rotate,sustain)*(1.f-smoothStep(.24f,.62f,brake));
    driftBlend=approach(driftBlend,intention,intention>driftBlend?4.7f:rf::mix(5.1f,2.8f,driftInput),dt);

    const float base=steeringLimit(travel);
    const float frontAuthority=frontLoad>1.f?frontGrip/frontLoad:1.f;
    const float reducedGrip=(1.f-smoothStep(.45f,1.05f,frontAuthority))*contact;
    const float mass=s.operatingMass(fuel);
    const float frontShare=s.frontWeight;
    // Tire loads already include the aerodynamic forces through the suspension.
    const float acceleration=std::min(frontReserve/frontShare,rearReserve/(1.f-frontShare))/mass;
    const float confidence=contact*smoothStep(.44f,.83f,load/(mass*gravity));
    const float lateralLimit=rf::mix(gravity*setup.grip,rf::clamp(acceleration,gravity*.22f,gravity*2.35f),confidence);
    // Let a wet tire build the slip angle it needs to turn. The reserve caps
    // the requested yaw, while the actual wheel angle also has to bend the tread.
    const float tireCompliance=.98f+.48f*reducedGrip;
    const float contactRack=std::atan(s.wheelbase*lateralLimit*tireCompliance/std::max(144.f,travel*travel));
    const float rack=rf::mix(base,std::min(base,contactRack),highwaySteering(travel)*confidence*(1.f-driftBlend)*(1.f-slide));
    const float nominal=steerInput*rack;
    const float maxYaw=lateralLimit/std::max(8.f,travel);
    const float driverYaw=rf::clamp(longitudinal*std::tan(nominal)/s.wheelbase,-maxYaw,maxYaw);
    const float allowedSlip=rf::mix(.044f-highSpeed*(.005f+.006f*reducedGrip),.33f,driftBlend);
    const float slipError=std::copysign(std::max(0.f,std::abs(slip)-allowedSlip),slip);
    const float driftYaw=rf::mix(driverYaw,-std::copysign(maxYaw*.59f,slip),driftBlend*slide*.78f);
    // As the driver releases the rack, use light differential braking to settle yaw and sideslip.
    const float realign=(1.f-steeringDemand)*(1.f-driftBlend)*(1.f-smoothStep(.09f,.18f,std::abs(slip)));
    // A small lateral disturbance should settle on the tire patches. Align
    // with the direction of travel only as the vehicle develops a real slide.
    const float followSlip=slip*1.65f*smoothStep(.027f,.103f,std::abs(slip));
    const float desired=driftYaw+rf::mix(slipError*rf::mix(2.4f,1.70f,driftBlend),followSlip,realign);
    const float excess=yaw-desired;
    const float risk=std::max(smoothStep(allowedSlip,allowedSlip+.12f,std::abs(slip)),
        smoothStep(maxYaw+.13f,maxYaw+.72f,std::abs(yaw))*(1.f-driftBlend));
    const float recovery=realign*smoothStep(.029f,.30f,std::abs(excess))*(.60f+.13f*highSpeed);
    const float correction=contact*std::max(recovery,risk*smoothStep(.07f,.66f,std::abs(excess)));
    stability=correction;

    const float frontFlow=std::atan2(lateral+yaw*(s.axlePosition(true)-s.massCenter()),std::max(2.5f,longitudinal));
    const float counter=std::max(0.f,std::copysign(1.f,slip)*steerInput);
    // Leave room to countersteer and recover large slides. Ordinary steering returns to centre on release.
    const float incipient=smoothStep(.022f,.11f,std::abs(slip))*highSpeed*(1.f-driftBlend);
    const float flowControl=contact*std::max(slide,.46f*incipient)*(1.f-.09f*driftBlend);
    const float extra=flowControl*rf::clamp(std::abs(slip)*.22f,0.f,.081f)*counter;
    const float largeSlide=smoothStep(.11f,.21f,std::abs(slip));
    const float assistance=std::max({driftInput,driftBlend,largeSlide,highSpeed*.88f});
    const float alignment=rf::clamp(frontFlow,-.53f,.53f)*flowControl*assistance;
    const float neutral=(1.f-smoothStep(.006f,.075f,std::abs(requestedInput)))*contact*highSpeed*
        (1.f-parkingBrake_)*(1.f-overdrive)*(1.f-slide)*(1.f-smoothStep(.07f,.45f,brake));
    float neutralTrim=rf::clamp(-yaw*.075f,-base*.67f,base*.67f)*neutral;

    // Yaw damping alone cannot reject steady crosswinds or uneven water drag.
    // Remember the driver's straight line only while the wheel stays centred.
    // Steering works through the front contact patches, including their grip limit.
    const bool tracking=rf::dot(course_.right,course_.right)>.5f;
    const bool straight=requestedInput==0.f && !input.reverse && longitudinal>18.f && parkingBrake_<.03f &&
        brake<.14f && driftBlend<.02f && std::abs(yaw)<(tracking?.22f:.075f) && std::abs(slip)<(tracking?.08f:.032f);
    if (!straight) {
        course_={};
    } else if (confidence<=.75f || contacts<3) {
        // Keep the reference across a short crest without steering in the air.
        if (tracking && (course_.unloadedSeconds+=dt)>.35f) course_={};
    } else {
        if (!tracking) {
            course_.right=rf::normalized(V3{forward.z,0.f,-forward.x});
            course_.offset=rf::dot(state.position,course_.right);
        }
        course_.unloadedSeconds=0.f;
        const float across=rf::dot(state.velocity,course_.right);
        const float offset=rf::dot(state.position,course_.right)-course_.offset;
        // A collision or a lane change must not pull the car back across traffic.
        if (std::abs(offset)>1.5f) course_={};
        else {
            const float centring=1.32f*across+1.12f*rf::clamp(offset,-.9f,.9f);
            const float correctionAngle=.63f*slip-.235f*yaw-centring/travel;
            const float assist=confidence*smoothStep(18.f,36.f,longitudinal);
            neutralTrim=rf::mix(neutralTrim,rf::clamp(correctionAngle,-.025f,.025f),assist);
        }
    }
    const float trim=neutralTrim+rf::clamp(-excess*.127f,-.115f,.115f)*flowControl*assistance*(1.f-.28f*counter);
    const float impairment=steeringImpairment(damage);
    const float physicalLock=s.steeringLockDegrees*rf::pi/180.f*lockFraction(impairment);
    const float envelope=std::min(physicalLock,base+std::abs(alignment+trim)+extra);
    const float requested=rf::clamp(nominal+alignment+trim+std::copysign(extra,steerInput),-envelope,envelope);
    const float centreResponse=(1.f-driftInput)*(1.f-largeSlide)*rf::mix(20.f,15.f,highSpeed);
    const float response=rf::mix(36.f,14.5f,highSpeed)*(1.f-.56f*impairment)+slide*contact*10.8f+centreResponse;
    steering=rf::clamp(rf::mix(steering,requested,rf::dampingWeight(response,dt)),-envelope,envelope);
    if (std::abs(requested-steering)<.00008f) steering=requested;

    return std::copysign(correction,excess);
}

} // namespace relay
