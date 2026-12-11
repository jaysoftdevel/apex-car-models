#pragma once

#include "vehicle/calibration.hpp"

#include <cmath>

namespace relay::vehicle_detail {

// Combined-slip brush adhesion. Slip is weighted by the two stiffnesses
// before evaluating the shared adhesion limit. Once the tread is sliding,
// the same force budget is shared by the two components of tread motion.
inline float tireBrushScale(float longitudinal,float lateral) {
    constexpr float fullSlip=1.42f;
    const float demandSquared=longitudinal*longitudinal+lateral*lateral;
    const float demand=std::sqrt(demandSquared);
    if (demand>=fullSlip) return 1.f/demand;
    const float fraction=demand/fullSlip;
    return (3.f-fraction*(3.f-fraction))/fullSlip;
}

struct TireContact {
    float longitudinalLimit{}, lateralLimit{};
    float lateralDemand{};

    float longitudinalForce(float demand) const {
        return demand*longitudinalLimit*tireBrushScale(demand,lateralDemand);
    }

    float lateralForce(float demand) const {
        return lateralDemand*lateralLimit*tireBrushScale(demand,lateralDemand);
    }
};

inline float tireSlidingRetention(float normalizedSlip,float slidingGrip,bool front) {
    return rf::mix(1.f,slidingGrip,smoothStep(1.0f,front?2.80f:3.33f,normalizedSlip));
}

inline float tireSlipReference(float wheelHeadingSpeed) {
    // Keep slip stiffness finite and continuous as the wheel changes direction.
    constexpr float crawlReference=3.25f;
    return std::sqrt(wheelHeadingSpeed*wheelHeadingSpeed+crawlReference*crawlReference);
}

} // namespace relay::vehicle_detail
