#pragma once

#include "vehicle_fitment.hpp"
#include <algorithm>
#include <cmath>
#include <optional>

namespace relay::vehicle_detail {

// The rigid box includes mirror width and stops short of the bumpers.
// Intersect the contact ray with the imported exterior depth fields.
// Prefer the actual impact ray, including at oblique hits.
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
        if (!std::isfinite(gap)) break;
        sample+=inward*(gap/component);
        if (rf::distance(sample,at)>limit) break;
        if (std::abs(gap)<.004f || std::abs(component)>.9999f) return sample;
    }
    // The box's vertical edges can lie entirely outside a rounded corner.
    // Only at those edges, sample toward the centre along the struck face.
    // Preserve contact height and never search out of a wheel arch or grille.
    if ((!longitudinal && !lateral) || y>.5f || sign*(longitudinal?at.z:at.x)<=0.f ||
        std::abs(std::abs(at.x)-car.width*.474f)>.060f ||
        std::abs(std::abs(at.z-car.massCenter())-car.length*.460f)>.060f ||
        std::abs(at.z)<car.length*.39f) return {};
    const float reach=std::min(.34f,limit);
    float best=reach*reach;
    std::optional<V3> closest;
    for (unsigned i=1;i<=11u;++i) {
        const float inset=.02f*float(i);
        if (inset*inset>=best) break;
        auto p=at;
        if (longitudinal) p.x-=std::copysign(inset,p.x);
        else p.z-=std::copysign(inset,p.z);
        const float gap=fit.contactGap(face,sign,p);
        const float distance2=gap*gap+inset*inset;
        if (!std::isfinite(gap) || distance2>=best) continue;
        if (longitudinal) p.z+=gap;
        else p.x+=gap;
        if (std::abs(p.x)<car.width*.33f || std::abs(p.z)<car.length*.39f) continue;
        best=distance2;
        closest=p;
    }
    return closest;
}
} // namespace relay::vehicle_detail
