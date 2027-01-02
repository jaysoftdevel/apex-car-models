#pragma once

#include "vehicle.hpp"
#include <optional>

namespace relay {
// Catalog status is shared with the async vehicle loader. Files are immutable
// for the session, including when mounted from relay-vehicles.pak.
bool bodyPackAvailable(CarClass car);

// Actual installed mesh extents in metres, centred over the road, +Z forward.
// Empty for stock, unsupported models and until the asset worker completes.
struct BodyPackBounds { V3 min{},max{}; };
std::optional<BodyPackBounds> bodyPackBounds(CarClass car,BodyPart slot,unsigned variant);
}
