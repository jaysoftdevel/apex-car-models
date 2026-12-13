#pragma once

#include "vehicle_art.hpp"
#include <optional>

namespace relay {
enum class DriverView { Exterior, PlayerExterior, Cockpit };

struct DriverAppearance {
    Color skin,hair,jacket,helmet;
    unsigned style{};
    bool woman{};
    bool operator==(const DriverAppearance&) const;
};

class DriverArt {
public:
    explicit DriverArt(gfx::Renderer&);
    ~DriverArt();
    DriverArt(const DriverArt&)=delete;
    DriverArt& operator=(const DriverArt&)=delete;

    void draw(const VehicleArt&,const Mat4& pose,const VehicleLook&,float distance,uint64_t carId,
              float time,unsigned detail,bool raceDriver,DriverView view=DriverView::Exterior,
              const DriverAppearance* appearance=nullptr);

private:
    gfx::Renderer& renderer_;
    gfx::MeshId limb_{},neck_{},torsoFar_{};
    std::array<gfx::MeshId,2> torso_{},hand_{},civilian_{},helmet_{};
    std::array<gfx::MeshId,2> careerHeads_{};
    std::optional<DriverAppearance> careerAppearance_;
};
}
