#pragma once

#include "vehicle/calibration.hpp"

#include <algorithm>
#include <cmath>

namespace relay::vehicle_detail {

inline constexpr float tireFullSlip=1.42f;

// Combined-slip brush adhesion. Slip is weighted by the two stiffnesses
// before evaluating the shared adhesion limit. Once the tread is sliding,
// the same force budget is shared by the two components of tread motion.
inline float tireBrushScale(float longitudinal,float lateral) {
    const float demandSquared=longitudinal*longitudinal+lateral*lateral;
    const float demand=std::sqrt(demandSquared);
    if (demand>=tireFullSlip) return 1.f/demand;
    const float fraction=demand/tireFullSlip;
    return (3.f-fraction*(3.f-fraction))/tireFullSlip;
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

    struct LongitudinalReaction { float force{},slope{}; };
    LongitudinalReaction longitudinalReaction(float demand) const {
        const float side2=lateralDemand*lateralDemand;
        const float along2=demand*demand;
        const float magnitude=std::sqrt(along2+side2);
        if (magnitude>=tireFullSlip) {
            const float scale=1.f/magnitude;
            return {longitudinalLimit*demand*scale,longitudinalLimit*side2*scale*scale*scale};
        }
        const float ratio=magnitude/tireFullSlip;
        const float scale=(3.f-ratio*(3.f-ratio))/tireFullSlip;
        const float derivative=magnitude>0.f?along2/magnitude*(2.f*ratio-3.f)/(tireFullSlip*tireFullSlip):0.f;
        return {longitudinalLimit*demand*scale,longitudinalLimit*std::max(0.f,scale+derivative)};
    }

    // The tire's frozen contact estimate is monotone. Newton's method handles
    // the usual rolling patch quickly, with a bracket for sharp grip changes.
    float solveRotation(float free,float speed,float radius,float inversePeak,
                        float dtOverInertia,float brakeTorque) const {
        const float impulse=radius*dtOverInertia;
        const float brakeStep=brakeTorque*dtOverInertia;
        const float stop=longitudinalForce(-speed*inversePeak)*impulse-free;
        if (std::abs(stop)<=brakeStep) return 0.f;
        const float drive=free+std::copysign(brakeStep,stop);
        const float gripRange=longitudinalLimit*impulse;
        const float rolling=speed/radius;
        float low=std::max(drive-gripRange,std::min(drive,rolling));
        float high=std::min(drive+gripRange,std::max(drive,rolling));
        float omega=std::clamp(rolling,low,high);
        const float gradient=radius*inversePeak*impulse;
        for (unsigned iteration=0;iteration<12u;++iteration) {
            const auto response=longitudinalReaction((omega*radius-speed)*inversePeak);
            const float residual=omega-drive+response.force*impulse;
            if (std::abs(residual)<=.0002f || high-low<=.0004f) return omega;
            if (residual>0.f) high=omega;
            else low=omega;
            const float next=omega-residual/(1.f+response.slope*gradient);
            omega=next>low && next<high?next:(low+high)*.5f;
        }
        return omega;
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

inline float tireAquaplaning(float waterDepth,float speed,float drainage,float relativeLoad) {
    // A lightly loaded contact needs less hydrodynamic pressure to lift.
    // Bound the load correction so a wheel crossing a curb recovers evenly.
    const float pressureScale=1.f+.115f*std::clamp(relativeLoad-1.f,-.85f,.85f);
    const float planingSpeed=1.77f*std::sqrt(roadTires.pressureKPa)*(1.f+.24f*drainage)*pressureScale;
    const float film=rf::clamp((waterDepth-.00065f-.0016f*drainage)/.0058f);
    return film*rf::clamp((speed-planingSpeed*.75f)/(planingSpeed*.64f));
}

} // namespace relay::vehicle_detail
