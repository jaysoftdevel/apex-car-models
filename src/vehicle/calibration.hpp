#pragma once

#include "vehicle.hpp"

namespace relay::vehicle_detail {

inline constexpr float gravity = 9.80665f;
inline constexpr float airDensity = 1.225f;
inline constexpr float radToRpm = 60.f/(rf::pi*2.f);
struct TireCalibration { float pressureKPa, drainage, verticalRate, antiRoll; };
inline constexpr TireCalibration roadTires{206.f,.56f,221000.f,.13f};

inline float approach(float current,float target,float rate,float dt) {
    return current+rf::clamp(target-current,-rate*dt,rate*dt);
}

inline float smoothStep(float low,float high,float value) {
    const float t=rf::clamp((value-low)/(high-low));
    return t*t*(3.f-2.f*t);
}

inline V3 axis(const Mat4& basis,V3 local) { return rf::transformVector(basis,local); }

} // namespace relay::vehicle_detail
