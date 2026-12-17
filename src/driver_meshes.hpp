#pragma once

#include "geometry.hpp"

namespace relay {
struct DriverAppearance;

namespace driver_mesh {
Mesh head(bool helmet,bool detailed,const DriverAppearance* appearance=nullptr);
Mesh torso(bool detailed);
Mesh restraint(float outerSide);
}
}
