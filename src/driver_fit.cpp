#include "driver_fit.hpp"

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
};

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

DriverFit::Rim measureRim(const jsd::MeshAsset& mesh,const Mat4& basis) {
    VehicleFitment::Bounds bounds;
    for (const auto& vertex:mesh.vertices) bounds.add(vertex.p);
    if (!bounds.valid) return {basis,Mat4::identity(),Mat4::identity(),.152f};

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
    const Quat tilt{std::sin(rake*.5f),0,0,std::cos(rake*.5f)};
    const auto derake=rf::compose({}, {-tilt.x,0,0,tilt.w});
    VehicleFitment::Bounds planeBounds;
    for (const auto& vertex:mesh.vertices) planeBounds.add(rf::transformPoint(derake,vertex.p));
    const auto size=planeBounds.max-planeBounds.min;
    const auto center=(planeBounds.max+planeBounds.min)*.5f;
    const auto rotation=rf::compose({},tilt);
    const auto plane=rf::compose(rf::transformPoint(rotation,center),tilt);
    const float radius=std::clamp(.25f*(size.x+size.y)-.016f,.105f,.205f);
    return {basis*plane,plane,rf::inverse(plane),radius};
}

} // namespace

V3 DriverFit::spine(float height,float brake) const {
    const float angle=backAngle(brake);
    return hips+V3{0,std::cos(angle),std::sin(angle)}*(height*stature);
}

DriverFit measureDriverFit(CarClass model,const jsd::SceneAsset& asset,const VehicleFitment& shell) {
    const auto& spec=carSpec(model);
    const auto profile=std::ranges::find(seats,model,&std::pair<CarClass,SeatProfile>::first);
    const auto seat=profile==seats.end()?SeatProfile{-spec.length*.041f,.12f}:profile->second;
    const auto transforms=jsd::sampleAnimation(asset,-1,0.f);
    const auto frame=rf::compose({0,0,-spec.massCenter()});
    const auto materialName=[&](const jsd::MeshAsset& mesh)->std::string_view {
        return mesh.material<0?std::string_view{}:asset.materials[std::size_t(mesh.material)].name;
    };
    DriverFit fit;
    V3 hub{spec.width*.20f,.30f,seat.station+.51f};
    for (std::size_t i=0;i<asset.nodes.size();++i) {
        const auto& node=asset.nodes[i];
        if (node.name!="LOD0/steering") continue;
        hub=rf::transformPoint(transforms[i],{});
        for (const int index:node.meshes) {
            const auto& mesh=asset.meshes[std::size_t(index)];
            if (materialName(mesh)=="Steering rim") {
                fit.rim=measureRim(mesh,frame*transforms[i]);
                break;
            }
        }
        break;
    }

    HeightSample cushion{hub.x,seat.station,.14f};
    const float heelStation=std::clamp(hub.z+.25f,seat.station+.57f,seat.station+.89f);
    const float heelWidth=std::clamp(spec.width*.055f,.087f,.108f);
    std::array<HeightSample,2> heels{{{hub.x-heelWidth,heelStation,-.055f},
                                     {hub.x+heelWidth,heelStation+.016f,-.055f}}};
    for (std::size_t i=0;i<asset.nodes.size();++i) {
        const auto& node=asset.nodes[i];
        // Meridian's seats and footwell are baked into its targa tub mesh.
        const bool tub=model==CarClass::MeridianR6 && node.name=="LOD0/body";
        if (node.name!="LOD0/cabin" && !tub) continue;
        for (const int index:node.meshes) {
            const auto& mesh=asset.meshes[std::size_t(index)];
            const auto material=materialName(mesh);
            const bool tubTrim=tub && material=="Coated trim";
            const bool cushions=material=="Seat cloth" || material=="Black leather" || tubTrim;
            const bool footwell=material=="Cabin carpet" || material=="Cabin graphite" || material=="Soft dash" || tubTrim;
            if (!cushions && !footwell) continue;
            const auto vertex=[&](std::size_t corner) {
                const auto point=mesh.indices.empty()?corner:std::size_t(mesh.indices[corner]);
                return rf::transformPoint(transforms[i],mesh.vertices[point].p);
            };
            const auto count=mesh.indices.empty()?mesh.vertices.size():mesh.indices.size();
            for (std::size_t triangle=0;triangle+2<count;triangle+=3) {
                const auto a=vertex(triangle),b=vertex(triangle+1),c=vertex(triangle+2);
                if (cushions) cushion.test(a,b,c);
                if (footwell) for (auto& sample:heels) sample.test(a,b,c);
            }
        }
    }

    fit.backrest=seat.recline;
    fit.hips={hub.x,cushion.value(-.082f)+.087f,seat.station-spec.massCenter()};
    for (unsigned side=0;side<heels.size();++side) {
        const auto& sample=heels[side];
        fit.heels[side]={sample.x,sample.value(-spec.ride+.125f)+.052f,sample.z-spec.massCenter()};
    }

    // Use the narrowest roof clearance around the resting head. Above an open
    // targa cabin the shell height can be its floor rather than its roofline.
    const float headStation=seat.station-std::sin(seat.recline)*.50f;
    float roof=spec.height-spec.ride;
    for (const float x:{hub.x-.105f,hub.x,hub.x+.105f})
        for (const float z:{headStation-.12f,headStation,headStation+.12f}) {
            const float top=shell.top(x,z,roof);
            if (top>fit.hips.y+.44f) roof=std::min(roof,top);
        }
    fit.stature=std::clamp((roof-fit.hips.y-.045f)/.618f,.74f,1.06f);
    fit.eyes=fit.spine(.503f)+V3{0,.032f,.081f}*fit.stature;
    return fit;
}

} // namespace relay
