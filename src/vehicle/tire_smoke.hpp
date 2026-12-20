#pragma once

#include "vehicle/calibration.hpp"

#include <algorithm>
#include <cmath>

namespace relay::vehicle_detail {

// A short-lived tread surface layer heats much faster than the carcass.
// Keep this estimate separate from the bulk temperature used for traction.
// patchSlip is the solver's combined slip in multiples of the grip peak.
inline void updateTreadSmoke(Wheel& wheel,float patchSlip,float treadWidth,float dt) {
    const auto& road=wheel.surface;
    const bool paved=road.surface==Surface::Asphalt || road.surface==Surface::Concrete ||
                     road.surface==Surface::Kerb;
    const bool contact=wheel.grounded && wheel.normalLoad>60.f && wheel.normal.y>.35f;
    const bool wet=road.surface==Surface::Wet || road.surface==Surface::WetConcrete;
    const float film=contact?(wet?1.f:smoothStep(.000015f,.00014f,road.waterDepth)):0.f;
    float watts=0.f;
    if (contact && paved && road.loose<.34f && film<1.f && patchSlip>1.f) {
        // The tread velocity relative to the ground is (v - omega*r, lateral).
        // Dissipated power = -F dot v_rel. Exclude elastic deformation near grip.
        const float loss=wheel.longitudinalForce*wheel.longitudinalSlipSpeed-
                         wheel.lateralForce*wheel.lateralSpeed;
        const float sliding=smoothStep(1.f,1.9f,patchSlip);
        watts=std::max(0.f,loss)*sliding*(1.f-film)*(1.f-rf::clamp(wheel.hydroplaning));
    }
    // Tuned effective skin heat capacity of 12 J/K at 265 mm. A fraction
    // of sliding work heats the rubber. Rolling brings cooler tread into
    // the patch and a water film removes stored heat especially quickly.
    const float capacity=12.f*std::clamp(treadWidth/.265f,.60f,1.65f);
    const float renewal=std::abs(wheel.groundSpeed+wheel.longitudinalSlipSpeed);
    const float cooling=1.85f+.018f*renewal+14.f*film;
    wheel.treadRiseK=std::min(320.f,(wheel.treadRiseK+dt*(.24f*watts/capacity))/(1.f+dt*cooling));
    // Fresh smoke needs both sustained heating and current abrasion.
    // Previously shed particles continue to drift once the tire grips again.
    wheel.rubberSmoke=smoothStep(105.f,205.f,wheel.treadRiseK)*smoothStep(3500.f,38000.f,watts)*(1.f-film);
}

} // namespace relay::vehicle_detail
