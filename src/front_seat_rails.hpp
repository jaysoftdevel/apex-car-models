#pragma once

#include "vehicle_fitment.hpp"
#include <span>

namespace relay {

float slideFrontSeats(CarClass,jsd::SceneAsset&,std::span<const Mat4> transforms);

} // namespace relay
