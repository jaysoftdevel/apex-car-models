#include "vehicle.hpp"

#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>

namespace {
using namespace relay;
struct FlatGround final : TerrainSurface {
    float elevation(float,float) const override { return 0.f; }
    GroundSample ground(float,float,bool) const override { return {}; }
    GroundSample tirePatch(V3,V3,float,float) const override { return {}; }
};
void check(jsd::PhysicsWorld& world,CarClass model) {
    const auto& spec=carSpec(model);
    const auto require=[&](bool ok,const char* why) {
        if (!ok) throw std::runtime_error(std::string(spec.name)+" / "+why);
    };
    Vehicle car(world,model,{},spec.color,spec.tank*.75f);
    const float stock=car.steerRange();
    require(car.condition()==1.f && car.healthPower()==1.f && car.engineDistress()==0.f &&
            car.steeringBias()==0.f && stock>0.f,"healthy baseline");
    float lastPower=1.f,lastLock=stock;
    for (float wear:{.15f,.45f,.68f,.9f,.979f}) {
        car.damage={.body=wear,.engine=wear};
        require(car.healthPower()>0.f && car.healthPower()<lastPower && car.steerRange()<lastLock &&
                car.steerRange()>stock*.5f,"damage progression");
        lastPower=car.healthPower();
        lastLock=car.steerRange();
    }
    car.damage={.alignment=.85f};
    car.state.velocity={0,0,85};
    const float bias=car.steeringBias();
    require(car.condition()<1.f && bias>0.f && bias<.33f*car.steerRange(),"high-speed pull");
    car.damage.alignment*=-1.f;
    require(car.steeringBias()==-bias,"mirrored pull");
    car.state.velocity={};
    car.damage={};
    car.damage.tires[1]=.9f;
    const float front=car.steerRange();
    car.damage.tires={0,0,.9f,0};
    require(front<car.steerRange() && car.steerRange()<stock && car.healthPower()==1.f &&
            car.engineDistress()==0.f,"axle grip should not cause engine faults");
    car.damage={.detached=crashPart(CrashPart::RightFrontWheel)};
    require(car.condition()<.2f && car.steerRange()<stock,"lost wheel");
    car.damage={.body=.995f};
    require(car.disabled() && car.healthPower()==0.f && car.engineDistress()==1.f &&
            car.steerRange()>0.f,"structural wreck");
    car.damage={};
    require(car.condition()==1.f && car.healthPower()==1.f && car.steerRange()==stock,"repair");

    const auto hit=[&](float station,V3 normal) {
        car.damage={};
        const V3 local{0,0,spec.length*station-spec.massCenter()};
        car.collide(car.state,car.state.position+local,normal,11.f,{},local);
        return car.damage.engine;
    };
    const float nose=hit(.45f,{0,0,-1}), tail=hit(-.45f,{0,0,1}), side=hit(-.17f,{1,0,0});
    const auto mount=spec.stats?spec.stats->position:std::string_view{"front"};
    if (mount=="front") require(nose>tail,"front engine impact");
    if (mount=="rear") require(tail>nose,"rear engine impact");
    if (mount=="mid") require(side>nose && side>tail,"mid engine impact");
    if (mount=="dual") require(nose==tail && nose>side,"dual motor impact");

    // Hold the car on a virtual dynamometer. Compare identical inputs with a
    // fixed wheel speed, keeping suspension, powertrain and steering active.
    struct Response { float throttle,steer,load,boost,brake; };
    const auto measure=[&](Damage damage) {
        Vehicle v(world,model,{},spec.color,spec.tank*.75f);
        v.state.position={0,spec.ride+v.setup.rideOffset,0};
        v.damage=damage;
        FlatGround ground;
        constexpr float step=1.f/120.f;
        const Control demand{.throttle=1.f,.steer=1.f};
        v.apply(world,ground,demand,step);
        const float initialThrottle=v.throttle,initialRack=v.steering;
        for (int i=0;i<120;++i) {
            for (auto& wheel:v.wheels) wheel.omega=0.f;
            v.apply(world,ground,demand,step);
        }
        const float torque=v.engineLoad(),pressure=v.superchargerPressureBar;
        v.apply(world,ground,{.brake=1.f},step);
        return Response{initialThrottle,initialRack,torque,pressure,v.brake};
    };
    const auto good=measure({}), hurt=measure({.body=.56f,.engine=.60f}), broken=measure({.engine=.98f});
    require(good.throttle>hurt.throttle && hurt.throttle>broken.throttle && broken.throttle==0.f,
            "pedal response");
    require(good.steer>hurt.steer && hurt.steer>0.f && broken.steer>0.f,"rack response");
    require(good.load>hurt.load && hurt.load>0.f && broken.load<=0.f,"actual shaft output");
    if (spec.upgrades.superchargerBoostBar>0.f)
        require(good.boost>hurt.boost && hurt.boost>broken.boost,"compressor pressure");
    require(good.brake>0.f && good.brake==hurt.brake && hurt.brake==broken.brake,"service brake response");
}
}

int main() {
    jsd::PhysicsWorld world({0,-9.80665f,0},1);
    unsigned count=0;
    for (unsigned i=0;i<relay::carModelCount;++i) {
        const auto model=relay::CarClass(i);
        if (!relay::playableCar(model) && !relay::installedTraffic(model)) continue;
        check(world,model);
        ++count;
    }
    std::cout<<"Condition and repair checks passed for "<<count<<" cars\n";
}
