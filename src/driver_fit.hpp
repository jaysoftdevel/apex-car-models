#pragma once

#include "vehicle_fitment.hpp"

namespace relay {

// Positions in the same mass-centre-relative chassis space as the camera.
struct SeatFit {
    V3 hips, eyes;
    std::array<V3,2> heels;
    float backrest{}, stature=1.f;

    float backAngle(float brake=0.f) const { return -backrest+.10f*rf::clamp(brake); }
    V3 spine(float height,float brake=0.f) const;
};

inline constexpr unsigned maximumVehicleSeats=4;
struct DriverFit : SeatFit {
    struct Rim {
        Mat4 chassis;
        Mat4 fromPlane, toPlane;
        float halfWidth,halfHeight;
    };
    std::optional<Rim> rim;
    std::array<SeatFit,maximumVehicleSeats-1u> passengers{};
    unsigned seats=2;
};

unsigned vehicleSeatCount(CarClass);
// Fit the authored wheel and seat meshes before uploading any vehicle LODs.
DriverFit alignCockpit(CarClass,jsd::SceneAsset&,const VehicleFitment&);

} // namespace relay
