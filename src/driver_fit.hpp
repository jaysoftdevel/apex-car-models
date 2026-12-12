#pragma once

#include "vehicle_fitment.hpp"

namespace relay {

// Positions in the same mass-centre-relative chassis space as the camera and driver.
struct DriverFit {
    struct Rim {
        Mat4 chassis;
        Mat4 fromPlane, toPlane;
        float radius;
    };

    V3 hips, eyes;
    std::array<V3,2> heels;
    float backrest{}, stature=1.f;
    std::optional<Rim> rim;

    float backAngle(float brake=0.f) const { return -backrest+.054f*brake; }
    V3 spine(float height,float brake=0.f) const;
};

DriverFit measureDriverFit(CarClass,const jsd::SceneAsset&,const VehicleFitment&);

} // namespace relay
