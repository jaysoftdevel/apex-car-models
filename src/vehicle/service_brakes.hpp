#pragma once

namespace relay::service_brakes {
// Hardware gain and longitudinal bite are separate so a stronger pedal
// still respects ABS, tyre wear, combined cornering forces and water.
inline constexpr float torqueGain=1.20f;
inline constexpr float peakBite=1.085f;
// Wet service calibration acts only on the part of the footprint still
// in contact with pavement. Parking brake torque remains mechanical.
inline constexpr float wetTorqueGain=.12f;
inline constexpr float wetBiteGain=.15f;
}
