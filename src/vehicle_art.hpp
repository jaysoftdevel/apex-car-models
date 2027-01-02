#pragma once

#include "driver_fit.hpp"
#include "vehicle.hpp"
#include "vehicle_fitment.hpp"
#include "vehicle_internals.hpp"
#include "vehicle_lamps.hpp"
#include "vehicle_materials.hpp"
#include <jsd/assets.hpp>
#include <memory>
#include <optional>
#include <span>

namespace relay {
namespace gfx = rf::gfx;

struct VehicleLook {
    Color paint;
    BodyStyle style{};
    const Damage* damage{};
    float headlight{}, brake{}, wetness{}, dirt{}, steering{};
    bool reverse{};
    float speed{}, rpm{}, spoilerDeployment{};
    bool drawInCamera=true;
    unsigned indicators{};
    float headlampGain=1.f;
    float tailLampGain=1.f;
    float frontLampFill{};
    float rearLampFill{};
    bool stableShadow{};
    float brakeLampGain=1.f;
    bool npc{};
    float indicatorVisibility=1.f;
};

class VehicleArt {
public:
    VehicleArt(gfx::Renderer&,CarClass);
    ~VehicleArt();
    bool hasAuthoredLights() const { return rig_.authored(); }
    void drawAuthoredLights(const Mat4&,VehicleLampState,uint64_t instance,
                            float rearFade=1.f,float frontFade=1.f,float rearReach=0.f,
                            float beamScattering=0.f,float trafficBeamLimit=0.f) const;
    const gfx::Light& rearBank(unsigned bank,VehicleLampState state) const { return rig_.rearBank(bank,state); }
    CarClass model() const { return car_; }
    const VehicleFitment& fitment() const { return fitment_; }
    unsigned draw(const Mat4& pose,const VehicleLook&,std::span<const Wheel> wheels,float distance,
              uint64_t objectId,bool priority,unsigned detail=2,const VehicleStructureView* view=nullptr);
    void fragment(const Mat4& pose,CrashPart,V3 pivot,std::span<const PanelScar>,Color,const BodyStyle&,uint64_t objectId);
    bool requestParked(float distance,unsigned detail);
    void preloadParked(float distance,unsigned detail);
    void park(float distance,const VehicleLook&,float rideOffset=0.f,unsigned detail=2,
              const VehicleStructureView* view=nullptr);

    // In chassis coordinates, relative to the physics origin.
    const VehicleLamp& lamp(VehicleLampKind kind,unsigned side,unsigned level) const {
        return lamps_[level][unsigned(kind)][side];
    }
    const BrakeGeometry& brakes(unsigned level) const { return brakes_[level]; }
    bool usesFittedCockpit() const { return fittedCockpit_; }
    V3 driverEye() const { return driver_.eyes; }
    const DriverFit& driverFit() const { return driver_; }
    const std::optional<std::array<V3,4>>& windshieldCorners() const { return windshieldCorners_; }
    V3 deformedPoint(const Damage&,V3 chassisPoint) const;
    static float steeringWheelAngle(float steering) { return -steering*5.2f; }
    Color headlightTint() const;
    Color indicatorTint(VehicleLampKind kind,unsigned side,unsigned signals) const {
        return rig_.lens(kind,side,{false,false,false,signals});
    }
    float lampOutput(const Damage&,unsigned side,bool front,unsigned level) const;

    // File access and material preparation are CPU only. Upload on the render thread.
    static jsd::SceneAsset prepareAsset(CarClass);
    VehicleArt(gfx::Renderer&,CarClass,jsd::SceneAsset);
private:
    struct Part {
        const jsd::RigidModelPart* gpu{};
        gfx::MeshId inspectionMesh{};
        CrashPart panel=CrashPart::Count;
        int corner=-1;
        bool rotates{},identity{};
        int speedPlace=-1;
        unsigned speedSegment{};
        uint32_t id{};
        std::optional<unsigned> damageSpace;
        vehicle_material::OpticalSurface optics=vehicle_material::OpticalSurface::Solid;
        BodyPart slot=BodyPart::Count;
        unsigned variant{};
        bool selected(const BodyStyle& look) const { return !variant || look[slot]==variant; }
    };
    // Only model-space data is reusable. The draw-local GPU IDs below are
    // reset for each instance, even when two cars have identical damage.
    struct ProjectedSkin {
        decltype(Damage::scars) scars{};
        std::array<gfx::SurfaceMark,std::tuple_size_v<decltype(Damage::scars)>> marks{};
        std::size_t count{},used{};
        bool matches(std::span<const PanelScar>) const;
        std::span<const gfx::SurfaceMark> project(std::span<const PanelScar>,const VehicleFitment&,const CarSpec&);
    } skin_;
    std::vector<gfx::SurfaceDamageId> exteriorScratch_,interiorScratch_;
    static std::span<const Part> takePrimitive(std::span<const Part>&);
    void submitPrimitive(gfx::Draw&,std::span<const Part>,uint64_t objectId);
    gfx::Material finish(const Part&,const VehicleLook&,float lampOutput=1.f) const;
    gfx::SurfaceDamageId damageMarks(std::span<const gfx::SurfaceMark>,unsigned space) const;
    gfx::SurfaceDamageId partMarks(const Part&,std::span<const gfx::SurfaceMark>,std::span<gfx::SurfaceDamageId>) const;
    gfx::Renderer& renderer_;
    CarClass car_;
    VehicleFitment fitment_;
    DriverFit driver_;
    bool fittedCockpit_{};
    std::optional<std::array<V3,4>> windshieldCorners_;
    VehicleLightRig rig_;
    VehicleLamps lamps_;
    BrakeLenses brakes_;
    VehicleInternals internals_;
    jsd::GpuRigidModel model_;
    gfx::MeshId shellCaster_{},tyreCaster_{};
    std::array<std::vector<Part>,vehicleMeshLods> lods_;
    struct CarbonFinish;
    std::unique_ptr<CarbonFinish> carbon_;
    bool hasBodyPack_{};
    std::vector<Mat4> chassisToPart_{Mat4::identity()};
    unsigned internalIdBase_{};
};
}
