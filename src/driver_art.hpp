#pragma once

#include "vehicle_art.hpp"

namespace relay {
enum class DriverView { Exterior, PlayerExterior, Cockpit };

class DriverArt {
public:
    explicit DriverArt(gfx::Renderer&);
    ~DriverArt();
    DriverArt(const DriverArt&)=delete;
    DriverArt& operator=(const DriverArt&)=delete;

    void draw(const VehicleArt&,const Mat4& pose,const VehicleLook&,float distance,uint64_t carId,
              float time,unsigned detail,bool raceDriver,DriverView view=DriverView::Exterior);

private:
    gfx::Renderer& renderer_;
    gfx::MeshId limb_{},neck_{},torsoFar_{};
    std::array<gfx::MeshId,2> torso_{},hand_{},civilian_{},helmet_{};
};
}
