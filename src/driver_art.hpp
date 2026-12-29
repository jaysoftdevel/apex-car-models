#pragma once

#include "vehicle_art.hpp"
#include <memory>
#include <optional>

namespace relay {
enum class DriverView { Exterior, PlayerExterior, Cockpit };
class CareerHeadArt;
class CockpitArt;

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
    void prepareCareerHead(unsigned character);

    void draw(const VehicleArt&,const Mat4& pose,const VehicleLook&,float distance,uint64_t carId,
              float time,unsigned detail,bool raceDriver,DriverView view=DriverView::Exterior,
              const DriverAppearance* appearance=nullptr,unsigned occupiedSeats=1u);

private:
    void drawSeat(const DriverFit&,const Mat4&,const VehicleLook&,uint64_t objectId,float time,
                  unsigned seat,bool near,bool headDetail,bool raceDriver,DriverView,const DriverAppearance*);
    gfx::Renderer& renderer_;
    gfx::MeshId limb_{},neck_{},torsoNear_{},torsoFar_{};
    std::array<gfx::MeshId,2> restraint_{},hand_{},helmet_{};
    std::array<std::array<gfx::MeshId,2>,4> civilian_{};
    std::array<gfx::MeshId,2> careerHeads_{};
    std::optional<DriverAppearance> careerAppearance_;
    std::optional<unsigned> loadedCharacter_;
    std::unique_ptr<CareerHeadArt> careerHead_;
    std::unique_ptr<CockpitArt> cockpit_;
};
}
