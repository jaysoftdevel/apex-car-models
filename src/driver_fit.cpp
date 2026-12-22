#include "driver_fit.hpp"
#include "front_seat_rails.hpp"

#include <jsd/assets.hpp>

#include <algorithm>
#include <cmath>
#include <limits>

namespace relay {
namespace {

struct SeatProfile { float station,recline; };

// H-point stations measured on the production GLBs' front seat cushions.
constexpr std::array seats{
    std::pair{productionCar,SeatProfile{-.204f,.102f}},
    std::pair{careerStarterCar,SeatProfile{-.105f,.205f}},
    std::pair{CarClass::GritlineLorry,SeatProfile{1.98f,.12f}},
    std::pair{CarClass::Portliner,SeatProfile{3.21f,.12f}},
    std::pair{CarClass::QuarryRs,SeatProfile{-.189f,.085f}},
    std::pair{CarClass::Ironwood57,SeatProfile{-.234f,.361f}},
    std::pair{CarClass::MeridianR6,SeatProfile{.047f,.343f}},
    std::pair{CarClass::VeloraGt,SeatProfile{-.389f,.107f}},
    std::pair{CarClass::CipherGt,SeatProfile{.060f,.097f}},
    std::pair{CarClass::ArgentX10,SeatProfile{-.142f,.076f}},
    std::pair{CarClass::VesperR,SeatProfile{.054f,.098f}},
    std::pair{CarClass::EmberlineS,SeatProfile{-.156f,.094f}},
    std::pair{CarClass::CalderaR,SeatProfile{-.279f,.093f}},
    std::pair{CarClass::FoundryGt,SeatProfile{-.326f,.24f}},
    std::pair{CarClass::AsterGts,SeatProfile{-.301f,.11f}},
};

// Rear cushion stations and lateral centres measured on the runtime LOD0 cabins.
struct RearRow { float station,width,recline; };
constexpr std::array rearRows{
    std::pair{productionCar,RearRow{-.96f,.32f,.21f}},
    std::pair{CarClass::QuarryRs,RearRow{-1.19f,.32f,.22f}},
    std::pair{CarClass::Ironwood57,RearRow{-.99f,.34f,.23f}},
    std::pair{CarClass::VesperR,RearRow{-.84f,.30f,.19f}},
    std::pair{CarClass::EmberlineS,RearRow{-1.14f,.33f,.21f}},
    std::pair{CarClass::AsterGts,RearRow{-1.32f,.34f,.22f}},
    std::pair{careerStarterCar,RearRow{-1.02f,.34f,.11f}},
    std::pair{CarClass::GritlineCompact,RearRow{-.91f,.33f,.11f}},
    std::pair{CarClass::GritlineSedan,RearRow{-1.17f,.34f,.11f}},
    std::pair{CarClass::GritlineWagon,RearRow{-1.16f,.34f,.11f}},
};

const RearRow* rearRow(CarClass model) {
    const auto row=std::ranges::find(rearRows,model,&std::pair<CarClass,RearRow>::first);
    return row==rearRows.end()?nullptr:&row->second;
}

struct HeightSample {
    float x,z,limit;
    float y=-std::numeric_limits<float>::infinity();

    float value(float fallback) const { return std::isfinite(y)?y:fallback; }

    void test(V3 a,V3 b,V3 c) {
        if (x<std::min({a.x,b.x,c.x}) || x>std::max({a.x,b.x,c.x}) ||
            z<std::min({a.z,b.z,c.z}) || z>std::max({a.z,b.z,c.z})) return;
        const auto ab=b-a,ac=c-a;
        const float determinant=ab.x*ac.z-ab.z*ac.x;
        if (std::abs(determinant)<1e-8f) return;
        const float u=((x-a.x)*ac.z-(z-a.z)*ac.x)/determinant;
        const float v=(ab.x*(z-a.z)-ab.z*(x-a.x))/determinant;
        if (u<-.0001f || v<-.0001f || u+v>1.0001f) return;
        const float height=a.y+u*ab.y+v*ac.y;
        if (height<limit) y=std::max(y,height);
    }
};

struct WheelPlane { Mat4 frame; V3 center; float rake,halfWidth,halfHeight; };

Quat wheelTilt(float rake) {
    return {std::sin(rake*.5f),0,0,std::cos(rake*.5f)};
}

WheelPlane measureRim(const jsd::MeshAsset& mesh) {
    VehicleFitment::Bounds bounds;
    for (const auto& vertex:mesh.vertices) bounds.add(vertex.p);
    if (!bounds.valid) return {Mat4::identity(),{},0.f,.152f,.152f};

    // Measure the crown and foot of the ring so a wheel with baked-in rake
    // (such as Ironwood's) spins in its own plane and both hands stay on it.
    const auto crown=[&](bool high) {
        V3 total{};
        unsigned count=0;
        for (const auto& vertex:mesh.vertices) {
            const auto v=vertex.p;
            if (high?bounds.max.y-v.y>.032f:v.y-bounds.min.y>.032f) continue;
            total+=v;
            ++count;
        }
        return total/float(count);
    };
    const auto vertical=crown(true)-crown(false);
    const float rake=std::atan2(vertical.z,vertical.y);
    const auto tilt=wheelTilt(rake);
    const auto derake=rf::compose({}, {-tilt.x,0,0,tilt.w});
    VehicleFitment::Bounds planeBounds;
    for (const auto& vertex:mesh.vertices) planeBounds.add(rf::transformPoint(derake,vertex.p));
    const auto size=planeBounds.max-planeBounds.min;
    const auto center=(planeBounds.max+planeBounds.min)*.5f;
    const auto rotation=rf::compose({},tilt);
    const auto origin=rf::transformPoint(rotation,center);
    return {rf::compose(origin,tilt),origin,rake,std::clamp(size.x*.5f-.016f,.105f,.205f),
        std::clamp(size.y*.5f-.016f,.092f,.205f)};
}

DriverFit::Rim fitRim(CarClass model,jsd::SceneAsset& asset,const WheelPlane& measured,const Mat4& basis) {
    // The top of the rim leans away from the driver. A lorry has a more
    // reclined steering column, and the Foundry's quick release brings its
    // rim further back along the column.
    const float rake=(model==CarClass::GritlineLorry || model==CarClass::Portliner)?.53f:std::clamp(measured.rake,.21f,.54f);
    const auto tilt=wheelTilt(rake);
    auto center=measured.center;
    const float extension=model==CarClass::FoundryGt?.113f:0.f;
    center+=V3{0,extension*.19f,-extension};
    const auto plane=rf::compose(center,tilt);
    const auto adjustment=plane*rf::inverse(measured.frame);
    const float shaftLength=.18f+extension;
    const Quat shaftRotation=wheelTilt(rf::pi*.5f);
    const auto shaft=plane*rf::compose({0,0,.020f+shaftLength*.5f},shaftRotation,{.063f,shaftLength,.063f});
    const auto shaftNormals=plane*rf::compose({},shaftRotation);
    const auto shaftMesh=rf::gfx::makeCylinder(12);
    std::vector<bool> adjusted(asset.meshes.size());
    for (const auto& node:asset.nodes) {
        if (node.name.size()<5 || std::string_view(node.name).substr(4)!="/steering") continue;
        for (const int index:node.meshes) {
            const auto part=std::size_t(index);
            if (adjusted[part]) continue;
            adjusted[part]=true;
            auto& mesh=asset.meshes[part];
            for (auto& vertex:mesh.vertices) {
                vertex.p=rf::transformPoint(adjustment,vertex.p);
                vertex.n=rf::normalized(rf::transformVector(adjustment,vertex.n));
            }
            if (mesh.material<0 || asset.materials[std::size_t(mesh.material)].name!="Steering rim")
                continue;
            // The telescoping column joins the rotated hub to the dash even
            // when the rim is brought closer to the seat.
            const auto first=static_cast<unsigned>(mesh.vertices.size());
            for (auto vertex:shaftMesh) {
                vertex.p=rf::transformPoint(shaft,vertex.p);
                vertex.n=rf::normalized(rf::transformVector(shaftNormals,vertex.n));
                mesh.vertices.push_back(vertex);
            }
            if (!mesh.indices.empty())
                for (auto v=first;v<mesh.vertices.size();++v) mesh.indices.push_back(v);
        }
    }
    return {basis*plane,plane,rf::inverse(plane),measured.halfWidth,measured.halfHeight};
}

} // namespace

V3 SeatFit::spine(float height,float brake) const {
    const float angle=backAngle(brake);
    return hips+V3{0,std::cos(angle),std::sin(angle)}*(height*stature);
}

unsigned vehicleSeatCount(CarClass model) {
    return rearRow(model)?4u:2u;
}

DriverFit alignCockpit(CarClass model,jsd::SceneAsset& asset,const VehicleFitment& shell) {
    const auto& spec=carSpec(model);
    auto profile=std::ranges::find(seats,model,&std::pair<CarClass,SeatProfile>::first);
    if (profile==seats.end())
        profile=std::ranges::find(seats,vehicleCalibrationFamily(model),&std::pair<CarClass,SeatProfile>::first);
    auto front=profile==seats.end()?SeatProfile{-spec.length*.041f,.12f}:profile->second;
    const auto transforms=jsd::sampleAnimation(asset,-1,0.f);
    front.station+=slideFrontSeats(model,asset,transforms);
    const auto frame=rf::compose({0,0,-spec.massCenter()});
    const auto materialName=[&](const jsd::MeshAsset& mesh)->std::string_view {
        return mesh.material<0?std::string_view{}:asset.materials[std::size_t(mesh.material)].name;
    };
    DriverFit fit;
    V3 hub{spec.width*.20f,.30f,front.station+.51f};
    for (std::size_t i=0;i<asset.nodes.size();++i) {
        const auto& node=asset.nodes[i];
        if (node.name!="LOD0/steering") continue;
        hub=rf::transformPoint(transforms[i],{});
        for (const int index:node.meshes) {
            const auto& mesh=asset.meshes[std::size_t(index)];
            if (materialName(mesh)=="Steering rim") {
                const auto measured=measureRim(mesh);
                fit.rim=fitRim(model,asset,measured,frame*transforms[i]);
                hub=rf::transformPoint(transforms[i]*fit.rim->fromPlane,{});
                break;
            }
        }
        break;
    }

    const auto* rear=rearRow(model);
    fit.seats=vehicleSeatCount(model);
    const std::array<SeatProfile,maximumVehicleSeats> anchors{front,front,
        rear?SeatProfile{rear->station,rear->recline}:front,rear?SeatProfile{rear->station,rear->recline}:front};
    const std::array offsets{hub.x,-hub.x,rear?rear->width:0.f,rear?-rear->width:0.f};
    std::array<HeightSample,maximumVehicleSeats> cushions{};
    std::array<std::array<HeightSample,2>,maximumVehicleSeats> heels{};
    const float heelWidth=std::clamp(spec.width*.055f,.087f,.108f);
    for (unsigned index=0;index<fit.seats;++index) {
        const float station=anchors[index].station;
        const float heelStation=index<2u?std::clamp(hub.z+.25f,station+.53f,station+.86f):
            std::min(station+.54f,front.station-.30f);
        const bool lorry=(model==CarClass::GritlineLorry || model==CarClass::Portliner);
        cushions[index]=HeightSample{offsets[index],station,lorry?.47f:.15f};
        for (unsigned side=0;side<2u;++side)
            heels[index][side]=HeightSample{offsets[index]+(side==0u?-heelWidth:heelWidth),
                heelStation+(side==1u?.016f:0.f),lorry?.22f:-.056f};
    }
    for (std::size_t i=0;i<asset.nodes.size();++i) {
        const auto& node=asset.nodes[i];
        // Meridian's seats and footwell are baked into its targa tub mesh.
        const bool tub=model==CarClass::MeridianR6 && node.name=="LOD0/body";
        if (node.name!="LOD0/cabin" && !tub) continue;
        for (const int index:node.meshes) {
            const auto& mesh=asset.meshes[std::size_t(index)];
            const auto material=materialName(mesh);
            const bool tubTrim=tub && material=="Coated trim";
            const bool cushionMaterial=material=="Seat cloth" || material=="Black leather" || tubTrim;
            const bool footwell=material=="Cabin carpet" || material=="Cabin graphite" || material=="Soft dash" || tubTrim;
            if (!cushionMaterial && !footwell) continue;
            const auto vertex=[&](std::size_t corner) {
                const auto point=mesh.indices.empty()?corner:std::size_t(mesh.indices[corner]);
                return rf::transformPoint(transforms[i],mesh.vertices[point].p);
            };
            const auto count=mesh.indices.empty()?mesh.vertices.size():mesh.indices.size();
            for (std::size_t triangle=0;triangle+2<count;triangle+=3) {
                const auto a=vertex(triangle),b=vertex(triangle+1),c=vertex(triangle+2);
                for (unsigned seat=0;seat<fit.seats;++seat) {
                    if (cushionMaterial) cushions[seat].test(a,b,c);
                    if (footwell) for (auto& sample:heels[seat]) sample.test(a,b,c);
                }
            }
        }
    }

    for (unsigned index=0;index<fit.seats;++index) {
        auto& fitted=index==0u?static_cast<SeatFit&>(fit):fit.passengers[index-1u];
        const auto anchor=anchors[index];
        const float across=offsets[index];
        fitted.backrest=anchor.recline;
        fitted.hips={across,cushions[index].value(-.082f)+.082f,anchor.station-spec.massCenter()};
        for (unsigned side=0;side<2u;++side) {
            const auto& sample=heels[index][side];
            const float floor=std::min(sample.value(-spec.ride+.125f),fitted.hips.y-.175f);
            fitted.heels[side]={sample.x,floor+.050f,sample.z-spec.massCenter()};
        }

        // The narrowest roof section around the head limits seated height.
        // Below an open roof, floor geometry is excluded by the clearance test.
        float roof=spec.height-spec.ride;
        const float headStation=anchor.station-std::sin(anchor.recline)*.50f;
        for (const float x:{across-.093f,across,across+.093f})
            for (const float z:{headStation-.087f,headStation,headStation+.104f}) {
                const float top=shell.top(x,z,roof);
                if (top>fitted.hips.y+.41f) roof=std::min(roof,top);
            }
        fitted.stature=std::clamp((roof-fitted.hips.y-.046f)/.618f,index<2u?.67f:.59f,index<2u?1.035f:.96f);
        fitted.eyes=fitted.spine(.503f)+V3{0,.032f,.081f}*fitted.stature;
    }
    return fit;
}

} // namespace relay
