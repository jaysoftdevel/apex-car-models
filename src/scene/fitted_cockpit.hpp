#pragma once

#include "driver_fit.hpp"
#include <cmath>

namespace relay::scene_detail {

// Eye-relative metres. The windshield is shared by the visible seal, the
// driver's rain field and cover tests. Scale sideways about the chassis centre.
inline constexpr float paneTop=.83f, paneHalfWidth=.443f, gripRadius=.168f;
inline constexpr V3 upper{paneTop,.153f,.286f}, lower{1.f,-.281f,.94f};

inline std::array<V3,4> fittedGlass(V3 eye,float width) {
    const auto corner=[&](V3 p,float sign) {
        return V3{sign*p.x*width*paneHalfWidth,eye.y+p.y,eye.z+p.z};
    };
    return {corner(upper,-1),corner(upper,1),corner(lower,-1),corner(lower,1)};
}

inline DriverFit::Rim fittedRim(V3 eye) {
    constexpr float rake=.29f;
    const auto plane=rf::compose(eye+V3{0,-.302f,.484f},{std::sin(rake*.5f),0,0,std::cos(rake*.5f)});
    return {plane,plane,rf::inverse(plane),gripRadius,gripRadius};
}

} // namespace relay::scene_detail
