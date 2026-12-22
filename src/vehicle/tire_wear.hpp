#pragma once
#include "vehicle.hpp"
#include <algorithm>
#include <cmath>

namespace relay::tread {
// Accumulate in the existing per-corner condition so garages, collisions,
// race checkpoints and career storage all agree about the same set of tires.
inline float loss(const Wheel& w,float nominalLoad,float dt) {
    if (!w.grounded || w.normalLoad<60.f || dt<=0.f) return 0.f;
    const float speed=std::hypot(w.groundSpeed,w.lateralSpeed);
    const float load=std::clamp(w.normalLoad/std::max(1.f,nominalLoad),.15f,2.4f);
    const float slipWatts=std::max(0.f,w.longitudinalForce*w.longitudinalSlipSpeed)
        +std::max(0.f,-w.lateralForce*w.lateralSpeed);
    if (speed<.18f && slipWatts<150.f) return 0.f;
    // The rolling term is per metre. Skids, locked brakes and burnouts
    // remove rubber in proportion to the energy dissipated at the patch.
    const float thermal=1.f+1.5f*std::clamp((w.temperature-.72f)*2.5f,0.f,1.f);
    const float abrasion=(1.f+.29f*w.surface.loose)*(1.f-.36f*w.hydroplaning);
    // Halve the total tread loss, including the slip energy from a drift.
    // Crash damage is applied separately at impact.
    constexpr float wearRate=.5f;
    return wearRate*dt*abrasion*(speed*load*.000006f+thermal*std::min(slipWatts,220000.f)*.000000087f);
}
inline float grip(float used,bool wet) {
    const float t=std::clamp(used,0.f,1.f);
    return 1.f-t*(.10f+(wet?.41f:.30f)*t);
}
inline float remaining(const Damage& damage) {
    if (damage.missingParts()&wheelCrashParts) return 0.f;
    return std::clamp(1.f-*std::max_element(damage.tires.begin(),damage.tires.end()),0.f,1.f);
}
inline Color color(float left) {
    constexpr std::array<Color,4> stops{{{.98f,.15f,.12f,1},{1.f,.53f,.07f,1},
        {.21f,.87f,.49f,1},{.19f,.60f,1.f,1}}};
    const float v=std::clamp(left,0.f,1.f)*3.f;
    const auto i=std::min(2u,unsigned(v));
    const auto a=stops[i],b=stops[i+1];
    return {rf::mix(a.r,b.r,v-i),rf::mix(a.g,b.g,v-i),rf::mix(a.b,b.b,v-i),1.f};
}
} // namespace relay::tread
