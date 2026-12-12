#pragma once

#include "vehicle.hpp"
#include <frontier/culling.hpp>
#include <jsd/assets.hpp>

namespace relay {

struct VehicleStructureView {
    V3 eye;
    rf::CullingFrustum frustum;

    VehicleStructureView(const rf::gfx::Camera&,float aspect);
    bool sees(const Mat4& basis,const rf::VisibilityBounds&,V3 openingNormal) const;
};

class VehicleInternals {
public:
    static constexpr unsigned objectSlots=unsigned(CrashPart::Count);

    VehicleInternals(rf::gfx::Renderer&,const CarSpec&,const jsd::SceneAsset&);
    ~VehicleInternals();
    VehicleInternals(const VehicleInternals&)=delete;
    VehicleInternals& operator=(const VehicleInternals&)=delete;

    void draw(const Mat4&,const VehicleStructureView&,uint32_t missing,uint64_t id,
              rf::gfx::SurfaceDamageId marks) const;

private:
    struct Part {
        rf::gfx::MeshId mesh;
        rf::VisibilityBounds bounds;
        V3 openingNormal;
    };

    void add(CrashPart,V3 openingNormal,std::span<const rf::gfx::Vertex>);
    void release();
    rf::gfx::Renderer& renderer_;
    std::array<Part,objectSlots> parts_{};
};

} // namespace relay
