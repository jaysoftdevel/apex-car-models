#pragma once

#include "vehicle.hpp"
#include "vehicle_lamps.hpp"
#include <array>
#include <vector>

namespace jsd { struct SceneAsset; }

namespace relay {

// Measured from the stock car meshes. Chassis coordinates use the asset origin
// (before the physics mass-centre transform). Wheel bounds stay hub-local.
class VehicleFitment {
public:
    struct Bounds {
        V3 min{},max{};
        bool valid{};
        void add(V3 point);
    };
    struct WheelSeat {
        Bounds tyre;
        float treadRadius{},lipRadius{};
        std::array<float,vehicleMeshLods> minimumSag{};
    };

    VehicleFitment(CarClass,const jsd::SceneAsset&);
    const Bounds& body() const { return body_; }
    const Bounds& bounds(CrashPart part) const { return mounts_[unsigned(part)]; }
    const Bounds& grille() const { return grille_; }
    const Bounds& exhaust(unsigned bank) const { return exhausts_[bank]; }
    const WheelSeat& wheel(unsigned corner) const { return wheels_[corner]; }
    float top(float x,float z,float fallback) const;
    float side(float sign,float y,float z,float fallback) const;
    float end(float sign,float x,float y,float fallback) const;
    float mirror(float sign,float x,float y,float fallback) const;
    // Signed correction along one asset axis. Returns NaN across a cutout.
    enum class ContactFace { Side, End, Roof };
    float contactGap(ContactFace face,float sign,V3 point) const;

private:
    struct Surface {
        Surface(float lowU,float highU,unsigned countU,float lowV,float highV,unsigned countV);
        void triangle(V3 a,V3 b,V3 c,float minimumDepth);
        float sample(float u,float v,float fallback,bool contact=false) const;

        float u0,v0,du,dv;
        unsigned columns,rows;
        std::vector<float> depths;
    };

    Bounds body_;
    std::array<Bounds,unsigned(CrashPart::Count)> mounts_;
    Bounds grille_;
    std::array<Bounds,3> exhausts_;
    std::array<WheelSeat,4> wheels_;
    Surface top_;
    std::array<Surface,2> sides_,ends_,mirrors_;
};

} // namespace relay
