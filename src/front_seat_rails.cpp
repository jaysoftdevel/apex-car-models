#include "front_seat_rails.hpp"

#include <jsd/assets.hpp>
#include <algorithm>
#include <cmath>
#include <map>
#include <numeric>

namespace relay {
namespace {

struct Rail {
    CarClass model;
    float travel,inside,outside,back,front;
};

// Limits enclose the front buckets and seat-mounted trim in chassis metres.
// Each pair slides on the existing fore-aft rails. Rear benches stay in place.
constexpr std::array rails{
    Rail{CarClass::ArgentX10,.250f,.15f,.63f,-.64f,.057f},
    Rail{CarClass::QuarryRs,.198f,.12f,.60f,-.70f,.012f},
    Rail{CarClass::EmberlineS,.155f,.14f,.63f,-.64f,.061f},
    Rail{CarClass::CalderaR,.123f,.13f,.61f,-.81f,-.093f},
    Rail{CarClass::VeloraGt,.121f,.17f,.63f,-.86f,-.171f},
    Rail{CarClass::FoundryGt,.288f,.095f,.657f,-.751f,.025f},
    Rail{careerStarterCar,.086f,.11f,.633f,-.635f,.161f},
    Rail{CarClass::GritlineLorry,.086f,.21f,.75f,1.63f,2.28f},
    Rail{CarClass::Portliner,.086f,.21f,.75f,2.86f,3.51f}
};

bool seatMaterial(std::string_view material,CarClass model) {
    return material=="Seat cloth" || material=="Black leather" || material=="Contrast stitching" ||
        material=="Seat side upholstery" ||
        (model==CarClass::FoundryGt &&
         (material=="Cabin graphite" || material=="Harness" || material=="Machined alloy"));
}

bool slide(jsd::MeshAsset& mesh,const Mat4& basis,const Rail& rail) {
    const auto count=mesh.vertices.size();
    std::vector<std::size_t> links(count);
    std::iota(links.begin(),links.end(),std::size_t{0});
    const auto root=[&](std::size_t i) {
        while (links[i]!=i) {
            links[i]=links[links[i]];
            i=links[i];
        }
        return i;
    };
    // Weld positions for detection only, retaining authored UVs and hard edges.
    std::map<std::array<long,3>,std::size_t> positions;
    const auto point=[&](std::size_t i) { return rf::transformPoint(basis,mesh.vertices[i].p); };
    for (std::size_t i=0;i<count;++i) {
        const auto p=point(i);
        const auto previous=positions.try_emplace(
            std::array{std::lround(p.x*10000.f),std::lround(p.y*10000.f),std::lround(p.z*10000.f)},i).first;
        links[i]=root(previous->second);
    }
    const auto index=[&](std::size_t i) { return mesh.indices.empty()?i:std::size_t(mesh.indices[i]); };
    const auto end=mesh.indices.empty()?count:mesh.indices.size();
    for (std::size_t i=0;i+2u<end;i+=3u) {
        const auto first=root(index(i));
        links[root(index(i+1u))]=first;
        links[root(index(i+2u))]=first;
    }
    std::vector<VehicleFitment::Bounds> components(count);
    for (std::size_t i=0;i<count;++i) components[root(i)].add(point(i));
    std::vector<bool> seatPart(count);
    for (std::size_t i=0;i<count;++i) {
        const auto& box=components[i];
        if (!box.valid) continue;
        const bool atSeat=(box.min.x>=rail.inside && box.max.x<=rail.outside) ||
                          (box.max.x<=-rail.inside && box.min.x>=-rail.outside);
        seatPart[i]=atSeat && box.min.z>=rail.back && box.max.z<=rail.front;
    }
    const auto offset=rf::transformVector(rf::inverse(basis),{0,0,rail.travel});
    bool moved=false;
    for (std::size_t i=0;i<count;++i) if (seatPart[root(i)]) {
        mesh.vertices[i].p+=offset;
        moved=true;
    }
    return moved;
}

} // namespace

float slideFrontSeats(CarClass model,jsd::SceneAsset& asset,std::span<const Mat4> transforms) {
    auto rail=std::ranges::find(rails,model,&Rail::model);
    if (rail==rails.end()) rail=std::ranges::find(rails,vehicleCalibrationFamily(model),&Rail::model);
    if (rail==rails.end()) return 0.f;
    bool fitted=false;
    std::vector<bool> moved(asset.meshes.size());
    for (std::size_t i=0;i<asset.nodes.size();++i) {
        const auto& node=asset.nodes[i];
        if (!std::string_view(node.name).ends_with("/cabin")) continue;
        for (const int index:node.meshes) {
            auto& mesh=asset.meshes[std::size_t(index)];
            if (mesh.material<0 || !seatMaterial(asset.materials[std::size_t(mesh.material)].name,model)) continue;
            if (!moved[std::size_t(index)]) moved[std::size_t(index)]=slide(mesh,transforms[i],*rail);
            if (node.name=="LOD0/cabin" && moved[std::size_t(index)] &&
                asset.materials[std::size_t(mesh.material)].name=="Seat cloth") fitted=true;
        }
    }
    return fitted?rail->travel:0.f;
}

} // namespace relay
