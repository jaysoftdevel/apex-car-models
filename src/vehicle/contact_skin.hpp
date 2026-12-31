#pragma once

#include "vehicle_fitment.hpp"
#include <cmath>
#include <optional>

namespace relay::vehicle_detail {

// The rigid box includes mirror width and stops short of the bumpers.
// Intersect the contact ray with the imported exterior depth fields.
// Preserve the two coordinates in the contact plane, even at oblique hits.
// No nearby opaque skin (e.g. a wheel arch) means no paint stroke.
inline std::optional<V3> contactSkin(const VehicleFitment& fit,const CarSpec& car,V3 at,V3 inward) {
    using Face=VehicleFitment::ContactFace;
    const float x=std::abs(inward.x),y=std::abs(inward.y),z=std::abs(inward.z);
    const bool longitudinal=z>=x && z>=y;
    const bool lateral=!longitudinal && x>=y;
    if (!longitudinal && !lateral && inward.y>=0.f) return {};
    const float component=longitudinal?inward.z:lateral?inward.x:inward.y;
    if (std::abs(component)<.5f) return {};
    const float sign=component>0.f?-1.f:1.f;
    const float limit=longitudinal?.045f*car.length+std::abs(car.massCenter())+.095f:
        lateral?.13f*car.width+.045f:car.height*.48f;
    const auto face=longitudinal?Face::End:lateral?Face::Side:Face::Roof;
    V3 sample=at;
    for (unsigned i=0;i<4;++i) {
        const float gap=fit.contactGap(face,sign,sample);
        if (!std::isfinite(gap)) return {};
        sample+=inward*(gap/component);
        if (rf::distance(sample,at)>limit) return {};
        if (std::abs(gap)<.004f || std::abs(component)>.9999f) return sample;
    }
    return {};
}
} // namespace relay::vehicle_detail
