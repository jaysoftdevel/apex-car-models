#pragma once

namespace relay::service_brakes {
// Hardware gain and longitudinal bite are separate so a stronger pedal
// still respects ABS, tyre wear, combined cornering forces and water.
inline constexpr float torqueGain=1.20f;
inline constexpr float peakBite=1.085f;
}
