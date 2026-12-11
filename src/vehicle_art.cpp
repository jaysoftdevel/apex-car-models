#include "vehicle_art.hpp"
#include "vehicle_materials.hpp"
#include "scene/windshield_glass.hpp"
#include <frontier/platform.hpp>

#include <algorithm>
#include <stdexcept>
#include <unordered_map>

namespace relay {
namespace {
constexpr uint64_t parkedObject=1ull<<44;
constexpr std::array panelNames{
    std::pair{"hood_trim",CrashPart::Hood}, std::pair{"wing",CrashPart::Wing}, std::pair{"wing_strut",CrashPart::Wing},
    std::pair{"bumper_front",CrashPart::FrontBumper}, std::pair{"bumper_rear",CrashPart::RearBumper},
    std::pair{"rear_deck",CrashPart::RearDeck},
    std::pair{"mirror_neg",CrashPart::LeftMirror}, std::pair{"mirror_pos",CrashPart::RightMirror},
    std::pair{"skirt_neg",CrashPart::LeftSkirt}, std::pair{"skirt_pos",CrashPart::RightSkirt},
    std::pair{"headlamp_neg",CrashPart::LeftHeadlight}, std::pair{"headlamp_pos",CrashPart::RightHeadlight},
    std::pair{"taillamp_neg",CrashPart::LeftTaillight}, std::pair{"taillamp_pos",CrashPart::RightTaillight},
    std::pair{"signal_front_neg",CrashPart::LeftHeadlight}, std::pair{"signal_front_pos",CrashPart::RightHeadlight},
    std::pair{"signal_rear_neg",CrashPart::LeftTaillight}, std::pair{"signal_rear_pos",CrashPart::RightTaillight},
    std::pair{"window_side_neg",CrashPart::LeftWindow}, std::pair{"window_side_pos",CrashPart::RightWindow},
    std::pair{"window_rear",CrashPart::RearWindow}, std::pair{"windshield",CrashPart::Windshield},
};
struct ArtProfile {
    std::string_view deferred;
    V3 headlamp, taillamp, reverseLamp, driverEye;
    Color headlightTint;
    float speedometerTop=160.f*.44704f;
};
constexpr auto profile=ArtProfile{"LOD0/",{0.57f,0.137f,2.09f},{0.664f,0.192f,-2.163f},
        {0.483f,0.152f,-2.161f},{0.358f,0.521f,-0.235f},{1.f,0.91f,0.76f,1.f},220.f / 3.6f};
jsd::SceneAsset loadVehicleAsset(CarClass car) {
    if (!playableCar(car)) throw std::invalid_argument("The requested vehicle is not in the active fleet");
    const auto path=rf::executableDirectory()/"assets"/"vehicles"/(std::string(vehicleAssetStem(car))+".glb");
    return jsd::loadGltf(path,{},jsd::MeshStorage::Indexed);
}
V3 attachment(CarClass car,V3 position) {
    position.z-=carSpec(car).massCenter();
    return position;
}
std::array<std::optional<V3>,4> signalMounts(const jsd::SceneAsset& asset,CarClass car) {
    constexpr std::array<std::string_view,4> names{
        "LOD0/signal_front_neg","LOD0/signal_front_pos","LOD0/signal_rear_neg","LOD0/signal_rear_pos"};
    std::array<std::optional<V3>,4> mounts{};
    const auto transforms=jsd::sampleAnimation(asset,-1,0.f);
    for (std::size_t node=0;node<asset.nodes.size();++node) {
        const auto found=std::ranges::find(names,asset.nodes[node].name);
        if (found==names.end()) continue;
        V3 sum{};
        std::size_t count=0;
        for (const int index:asset.nodes[node].meshes) {
            for (const auto& vertex:asset.meshes.at(std::size_t(index)).vertices) {
                sum+=rf::transformPoint(transforms[node],vertex.p);
                ++count;
            }
        }
        if (count) mounts[std::size_t(found-names.begin())]=attachment(car,sum*(1.f/float(count)));
    }
    return mounts;
}
V3 lamp(CarClass car,V3 position,unsigned side) {
    if (!side) position.x=-position.x;
    return attachment(car,position);
}
Mat4 turn(V3 axis,float angle) {
    const auto v=axis*std::sin(angle*.5f);
    return rf::compose({}, {v.x,v.y,v.z,std::cos(angle*.5f)});
}
unsigned vehicleLod(float distance,bool priority,unsigned detail) {
    constexpr std::array primaryNear{0.f,12.f,20.f,35.f},primaryMid{20.f,36.f,54.f,84.f};
    constexpr std::array otherNear{0.f,4.f,10.f,24.f},otherMid{8.f,18.f,34.f,65.f};
    const float near=(priority?primaryNear:otherNear)[detail];
    const float middle=(priority?primaryMid:otherMid)[detail];
    return distance<near?0u:distance<middle?1u:2u;
}

using SurfaceMarks=std::array<gfx::SurfaceMark,std::tuple_size_v<decltype(Damage::scars)>>;

std::span<const gfx::SurfaceMark> visualMarks(std::span<const PanelScar> scars,SurfaceMarks& storage) {
    for (std::size_t i=0;i<scars.size();++i) {
        const auto& scar=scars[i];
        const float radius=std::min(scar.radius,5.f);
        const float crush=scar.visualCrush();
        // Amplify visible buckling without feeding its larger displacement
        // back into physical wear, save data or the paint scuff radius.
        const float depth=rf::length(scar.offset);
        const float gain=std::min(1.f+.35f*crush,radius*.4799f/std::max(depth,1e-6f));
        storage[i]={scar.center,scar.offset*gain,scar.travel,radius,scar.abrasion,crush};
    }
    return std::span(storage).first(scars.size());
}

bool brittleSurface(const gfx::Material& material,std::string_view name) {
    return material.glassIOR>0.f || name=="Window" || name.ends_with("lens");
}

}

VehicleArt::VehicleArt(gfx::Renderer& renderer,CarClass car)
    : VehicleArt(renderer,car,loadVehicleAsset(car)) {}

VehicleArt::VehicleArt(gfx::Renderer& renderer,CarClass car,jsd::SceneAsset asset)
    : renderer_(renderer),car_(car),fitment_(car,asset),
      windshieldCorners_(scene_detail::frontGlassCorners(asset,carSpec(car).massCenter())),
      signals_(signalMounts(asset,car)),
      model_(renderer,std::move(asset),profile.deferred,jsd::RigidTextureStorage::Compressed) {
    std::unordered_map<std::string,uint32_t> ids;
    std::array<std::array<bool,5>,3> core{};
    for (const auto& source:model_.parts()) {
        const std::string_view name=source.nodeName;
        if (name.size()<6 || !name.starts_with("LOD") || name[3]<'0' || name[3]>'2' || name[4]!='/')
            throw std::runtime_error("Invalid vehicle GLB part name: "+source.nodeName);
        const auto level=unsigned(name[3]-'0');
        const auto group=name.substr(5);
        auto& part=lods_[level].emplace_back();
        part.gpu=&source;
        const auto key=std::string(group)+"/"+source.materialName;
        part.id=ids.try_emplace(key,static_cast<uint32_t>(ids.size())).first->second;
        if (const auto panel=std::find_if(panelNames.begin(),panelNames.end(),[&](const auto& entry) {
                return group==entry.first;
            }); panel!=panelNames.end()) part.panel=panel->second;
        if ((group.starts_with("wheel") || group.starts_with("brake")) &&
            group.size()==6 && group.back()>='0' && group.back()<='3') {
            part.corner=group.back()-'0';
            part.rotates=group.starts_with("wheel");
            part.panel=static_cast<CrashPart>(unsigned(CrashPart::LeftFrontWheel)+unsigned(part.corner));
            if (part.rotates) core[level][1+part.corner]=true;
        }
        if (group.size()==8 && group.starts_with("speed_") &&
            group[6]>='0' && group[6]<='2' && group[7]>='0' && group[7]<='6') {
            part.speedPlace=group[6]-'0';
            part.speedSegment=unsigned(group[7]-'0');
        }
        if (group=="body") core[level][0]=true;
        if (group=="steering" && !driverSteeringWheel_)
            driverSteeringWheel_=rf::compose({0,0,-carSpec(car_).massCenter()})*source.transform;
        // Every chassis-mounted mesh participates, including the cabin and
        // small instruments. Wheel/brake meshes use their suspended hubs.
        if (part.corner<0) {
            const auto inverse=rf::inverse(source.transform);
            const auto existing=std::find_if(chassisToPart_.begin(),chassisToPart_.end(),
                [&](const Mat4& basis) { return basis.m==inverse.m; });
            part.damageSpace=static_cast<unsigned>(existing-chassisToPart_.begin());
            if (existing==chassisToPart_.end()) chassisToPart_.push_back(inverse);
        }
    }
    for (const auto& level:core)
        if (!std::all_of(level.begin(),level.end(),[](bool present) { return present; }))
            throw std::runtime_error("Vehicle GLB has an incomplete body or wheel set");
    if (ids.size()>=256u) throw std::runtime_error("Vehicle GLB exceeds its per-car draw ID range");
}
VehicleArt::~VehicleArt()=default;

gfx::SurfaceDamageId VehicleArt::damageMarks(std::span<const gfx::SurfaceMark> marks,unsigned space) const {
    if (marks.empty()) return {};
    if (space==0u) return renderer_.surfaceDamage(marks);
    SurfaceMarks local;
    const auto& basis=chassisToPart_[space];
    const float scale=std::max({rf::length(rf::transformVector(basis,{1,0,0})),
        rf::length(rf::transformVector(basis,{0,1,0})),rf::length(rf::transformVector(basis,{0,0,1}))});
    for (std::size_t i=0;i<marks.size();++i) {
        auto mark=marks[i];
        mark.center=rf::transformPoint(basis,mark.center);
        mark.radius=std::min(mark.radius*scale,5.f);
        mark.offset=rf::transformVector(basis,mark.offset);
        const float depth=rf::length(mark.offset);
        if (depth>mark.radius*.4799f) mark.offset=mark.offset*(mark.radius*.4799f/depth);
        mark.travel=rf::normalized(rf::transformVector(basis,mark.travel));
        local[i]=mark;
    }
    return renderer_.surfaceDamage(std::span(local).first(marks.size()));
}

gfx::SurfaceDamageId VehicleArt::partMarks(const Part& part,std::span<const gfx::SurfaceMark> marks,
                                          std::span<gfx::SurfaceDamageId> marksBySpace) const {
    if (marks.empty() || !part.damageSpace) return {};
    const unsigned space=*part.damageSpace;
    auto& local=marksBySpace[space];
    if (!local.value) local=damageMarks(marks,space);
    return local;
}

gfx::Material VehicleArt::finish(const Part& part,const VehicleLook& look,float lampOutput) const {
    const auto& name=part.gpu->materialName;
    auto material=part.gpu->material;
    material.castLocalShadow=false;
    material.surfaceWorld=false;
    if (name.starts_with("Paint")) {
        vehicle_material::paint(material,look.paint,paintResponse(look.style.paint,
            vehicle_material::factoryPaint(material)),look.wetness,look.dirt);
    } else if (name=="Tire") {
        vehicle_material::rubber(material,look.wetness,look.dirt);
    } else if (name=="Vinyl" || name=="Textured trim") {
        material.detail={205.f,.11f,.07f,.13f};
        material.wetness=look.wetness*.20f;
        material.dust=look.dirt*.35f;
    } else if (name.starts_with("Carbon")) {
        vehicle_material::carbon(material,look.wetness,look.dirt);
    } else if (name=="Window") {
        const bool front=part.panel==CrashPart::Windshield;
        material.albedo.a=front?.065f:.09f;
        material.metallic=0.f;
        material.roughness=std::clamp(material.roughness,.083f,.13f);
        material.glassIOR=front?1.52f:1.50f;
        material.grazingOpacity=.06f;
        material.probeReflectionsOnly=true;
    } else if (name=="Head reflector") {
        material.metallic=.96f;
        material.roughness=.175f;
        const auto lamp=headlightTint();
        const float intensity=5.8f*look.headlight*lampOutput;
        material.emissive={intensity*lamp.r,intensity*lamp.g,intensity*lamp.b,1};
    } else if (name=="Head lens" || name=="Fluted lens") {
        const auto lamp=headlightTint();
        // The cover scatters a small amount of light. The projector and DRLs feed HDR bloom.
        const float intensity=(name=="Head lens"?.14f:.08f)*look.headlight*lampOutput;
        material.emissive={intensity*lamp.r,intensity*lamp.g,intensity*lamp.b,1};
        material.roughness=std::max(.108f,material.roughness)+(1.f-lampOutput)*.26f;
        material.probeReflectionsOnly=true;
        if (material.alphaMode==gfx::AlphaMode::Blend) {
            material.glassIOR=1.49f;
            material.glassReflectance=0.f;
            material.grazingOpacity=.06f;
            material.glassThickness=0.f;
        }
    } else if (name=="Daytime ring") {
        const float intensity=(.64f+1.65f*look.headlight)*lampOutput;
        const auto tint=headlightTint();
        material.emissive={intensity*tint.r,intensity*tint.g,intensity*tint.b,1};
    } else if (name=="Tail lens") {
        const float intensity=(.52f*look.headlight+2.9f*look.brake)*lampOutput;
        material.roughness=std::max(material.roughness,(1.f-lampOutput)*.36f);
        material.emissive={intensity,intensity*.055f,intensity*.023f,1};
    } else if (name=="Stop lens") {
        const float intensity=2.9f*look.brake*lampOutput;
        material.emissive={intensity,intensity*.055f,intensity*.023f,1};
    } else if (name=="Indicator lens") {
        const unsigned side=part.panel==CrashPart::RightHeadlight || part.panel==CrashPart::RightTaillight?1u:0u;
        const float intensity=(look.indicators&(1u<<side))?5.3f*lampOutput:0.f;
        material.emissive={intensity,intensity*.31f,intensity*.018f,1.f};
        material.temporalReactive=true;
        material.doubleSided=true;
    } else if (name=="Reverse lens") {
        const float intensity=look.reverse?2.4f*lampOutput:0.f;
        material.emissive={intensity,intensity*.84f,intensity*.59f,1};
    } else if (name=="Wheel spokes" || name=="Wheel lips" || name=="Wheel barrels" || name=="Brake steel") {
        const bool rotor=name=="Brake steel";
        material.anisotropy=rotor?.59f:.40f;
        material.detail=rotor?gfx::MaterialDetail{310.f,.035f,.008f,.080f}:
            gfx::MaterialDetail{260.f,.040f,.009f,.044f};
        material.dust=look.dirt*(rotor?.17f:.24f);
        material.wetness=look.wetness*.16f;
    }
    if (name=="Tail lens" || name=="Stop lens" || name=="Tail glass" || name=="Fluted tail glass") {
        material.thinTransmission=.62f*lampOutput;
        material.subsurfaceRadius=.009f;
        material.subsurfaceColor={1.f,.11f,.039f,1.f};
        material.metallic=0.f;
        if (material.alphaMode==gfx::AlphaMode::Blend) {
            material.glassIOR=1.49f;
            material.glassThickness=0.f;
        }
    }
    return material;
}

void VehicleArt::draw(const Mat4& pose,const VehicleLook& requestedLook,std::span<const Wheel> wheels,float distance,
                      uint64_t objectId,bool priority,unsigned detail) {
    const auto& car=carSpec(car_);
    const int textureEdge=priority?4096:distance<30.f?1024:distance<70.f?512:256;
    model_.requestTextures(textureEdge,distance*(priority?.30f:1.f));
    auto look=requestedLook;
    look.paint=paintColor(look.style.paint,look.paint);
    const auto chassis=pose*rf::compose({0,0,-car.massCenter()});
    unsigned lod=vehicleLod(distance,priority,detail);
    if (lod==0u && !profile.deferred.empty()) {
        bool ready=true;
        for (const auto& part:lods_[0])
            ready=renderer_.requestMesh(part.gpu->mesh,distance*(priority?.30f:1.f)) && ready;
        if (!ready) lod=1;
    }
    const auto missing=look.damage?look.damage->missingParts():0u;
    std::optional<SurfaceMarks> storage;
    const auto marks=look.damage && look.damage->scarCount?
        visualMarks(std::span(look.damage->scars).first(look.damage->scarCount),storage.emplace()):
        std::span<const gfx::SurfaceMark>{};
    std::vector<gfx::SurfaceDamageId> marksBySpace(marks.empty()?0u:chassisToPart_.size());
    const auto chassisMarks=damageMarks(marks,0u);
    if (!marks.empty()) marksBySpace[0]=chassisMarks;

    std::array<Mat4,4> hubs{},rotating{};
    for (unsigned i=0;i<4;++i) {
        const auto mount=car.wheelMount(i);
        const float rest=car.ride+wheelMountHeight-car.radius(i<2);
        Wheel wheel{};
        wheel.springLength=rest;
        if (!wheels.empty()) wheel=wheels[i];
        const float twist=look.damage?rf::clamp((look.damage->tires[i]-.18f)*1.22f):0.f;
        auto hub=mount-V3{0,wheel.springLength,0};
        if (twist>0.f && !marks.empty()) {
            // Shift a damaged suspension towards its crushed wheel well while
            // retaining ground clearance and the physical tire contact shape.
            const auto well=hub+V3{0,.42f*car.radius(i<2),car.massCenter()};
            const auto offset=gfx::deformSurfacePoint(well,marks)-well;
            hub=hub+V3{rf::clamp(offset.x*.52f,-.15f,.15f),rf::clamp(offset.y*.18f,-.045f,.045f),
                rf::clamp(offset.z*.52f,-.16f,.16f)}*twist;
        }
        hubs[i]=pose*rf::compose(hub)*turn({0,1,0},wheel.steer);
        if (twist>0.f) hubs[i]=hubs[i]*turn({0,0,1},(i%2?.19f:-.19f)*twist);
        rotating[i]=hubs[i]*turn({1,0,0},wheel.angle);
    }
    constexpr unsigned lampFirst=unsigned(CrashPart::LeftHeadlight);
    std::array<float,4> lamps{1.f,1.f,1.f,1.f};
    if (look.damage) {
        for (unsigned i=0;i<lamps.size();++i) lamps[i]=lampOutput(*look.damage,i%2,i<2);
    }
    constexpr std::array<unsigned,10> numeralSegments{0x3f,0x06,0x5b,0x4f,0x66,0x6d,0x7d,0x07,0x7f,0x6f};
    constexpr std::array<unsigned,3> digitPlace{100,10,1};
    const auto speed=unsigned(rf::clamp(look.speed*3.6f+.5f,0.f,999.f));
    for (const auto& part:lods_[lod]) {
        if (part.speedPlace>=0) {
            const unsigned place=digitPlace[unsigned(part.speedPlace)];
            if (place>1 && speed<place) continue;
            const auto mask=numeralSegments[(speed/place)%10u];
            if (!(mask & (1u<<part.speedSegment))) continue;
        }
        if (part.panel!=CrashPart::Count && (missing&crashPart(part.panel))) continue;
        const auto group=std::string_view(part.gpu->nodeName).substr(5);
        const auto panel=unsigned(part.panel);
        float lamp=1.f;
        if (panel>=lampFirst && panel<lampFirst+lamps.size()) lamp=lamps[panel-lampFirst];
        if (part.panel==CrashPart::RearDeck) lamp=(lamps[2]+lamps[3])*.5f;
        gfx::Draw draw;
        draw.mesh=part.gpu->mesh;
        draw.material=finish(part,look,lamp);
        draw.objectId=objectId+part.id;
        draw.captureInProbes=false;
        draw.drawInCamera=look.drawInCamera;
        draw.modelMatrix=chassis*part.gpu->transform;
        if (part.corner>=0) {
            const unsigned corner=unsigned(part.corner);
            draw.modelMatrix=part.rotates?rotating[corner]:hubs[corner];
            if (part.gpu->materialName=="Tire" && !wheels.empty())
                draw.tireContact={car.radius(corner<2),wheels[corner].deflection};
        } else if (group=="steering") {
            draw.modelMatrix=*draw.modelMatrix*turn({0,0,1},steeringWheelAngle(look.steering));
        } else if ((group=="wing" || group=="wing_strut") && car.aero.activeRearWing) {
            const float deployment=rf::clamp(look.spoilerDeployment);
            draw.modelMatrix=chassis*rf::compose({0,.087f*deployment,0})*part.gpu->transform;
            if (group=="wing") draw.modelMatrix=*draw.modelMatrix*turn({1,0,0},.20f*deployment);
        } else if (group=="speedometer" || group=="tachometer") {
            const float amount=group=="speedometer"?look.speed/profile.speedometerTop:look.rpm/8000.f;
            draw.modelMatrix=*draw.modelMatrix*turn({0,0,1},rf::pi*(-.25f+1.5f*rf::clamp(amount)));
        }
        const auto partDamage=partMarks(part,marks,marksBySpace);
        draw.surfaceDamage={partDamage,partDamage.value!=0u && brittleSurface(draw.material,part.gpu->materialName)};
        renderer_.submit(draw);
    }
}

void VehicleArt::preloadParked(float distance,unsigned detail) {
    if (vehicleLod(distance,true,detail)!=0u || profile.deferred.empty()) return;
    std::vector<gfx::MeshId> meshes;
    meshes.reserve(lods_[0].size());
    for (const auto& part:lods_[0]) meshes.push_back(part.gpu->mesh);
    renderer_.preloadMeshes(meshes);
}

void VehicleArt::park(float distance,const VehicleLook& look,float rideOffset,unsigned detail) {
    std::array<Wheel,4> wheels{};
    const auto& car=carSpec(car_);
    for (unsigned i=0;i<wheels.size();++i)
        wheels[i].springLength=car.ride+rideOffset+wheelMountHeight-car.radius(i<2);
    draw(rf::compose({0,car.ride+rideOffset,car.massCenter()}),look,wheels,distance,parkedObject,true,detail);
}

void VehicleArt::fragment(const Mat4& pose,CrashPart panel,V3 pivot,std::span<const PanelScar> scars,Color paint,
                          const BodyStyle& style,uint64_t id) {
    const VehicleLook look{paintColor(style.paint,paint),style};
    const bool wheel=(crashPart(panel)&wheelCrashParts)!=0;
    if (wheel) scars={};
    SurfaceMarks storage;
    const auto marks=visualMarks(scars,storage);
    std::vector<gfx::SurfaceDamageId> marksBySpace(marks.empty()?0u:chassisToPart_.size());
    const auto chassisMarks=damageMarks(marks,0u);
    if (!marks.empty()) marksBySpace[0]=chassisMarks;
    const auto chassis=wheel?pose:pose*rf::compose(pivot*-1.f);
    for (const auto& part:lods_[1]) {
        if (part.panel!=panel || (part.corner>=0 && !part.rotates)) continue;
        gfx::Draw draw;
        draw.mesh=part.gpu->mesh;
        draw.material=finish(part,look,0.f);
        draw.modelMatrix=wheel?chassis:chassis*part.gpu->transform;
        draw.objectId=id+part.id;
        draw.captureInProbes=false;
        const auto partDamage=partMarks(part,marks,marksBySpace);
        draw.surfaceDamage={partDamage,partDamage.value!=0u && brittleSurface(draw.material,part.gpu->materialName)};
        renderer_.submit(draw);
    }
}

V3 VehicleArt::headlamp(unsigned side) const {
    const auto& housing=fitment_.bounds(side?CrashPart::RightHeadlight:CrashPart::LeftHeadlight);
    if (!housing.valid) {
        if (car_==productionCar) return lamp(car_,profile.headlamp,side);
        const auto& spec=carSpec(car_);
        return lamp(car_,{spec.width*.36f,spec.height*.48f-spec.ride,spec.length*.46f},side);
    }
    auto point=(housing.min+housing.max)*.5f;
    point.z=housing.max.z;
    return attachment(car_,point);
}
V3 VehicleArt::taillamp(unsigned side) const {
    const auto& housing=fitment_.bounds(side?CrashPart::RightTaillight:CrashPart::LeftTaillight);
    if (!housing.valid) {
        if (car_==productionCar) return lamp(car_,profile.taillamp,side);
        const auto& spec=carSpec(car_);
        return lamp(car_,{spec.width*.35f,spec.height*.51f-spec.ride,-spec.length*.46f},side);
    }
    auto point=(housing.min+housing.max)*.5f;
    point.z=housing.min.z;
    return attachment(car_,point);
}
V3 VehicleArt::reverseLamp(unsigned side) const {
    return taillamp(side)+V3{0.f,-.017f,-.004f};
}
std::optional<V3> VehicleArt::signalLamp(unsigned side,bool front) const {
    return signals_[side+(front?0u:2u)];
}
V3 VehicleArt::driverEye() const {
    if (car_==productionCar) return attachment(car_,profile.driverEye);
    const auto& spec=carSpec(car_);
    if (driverSteeringWheel_) {
        const auto hub=rf::transformPoint(*driverSteeringWheel_,{});
        return {hub.x,std::min(hub.y+.22f,spec.height-spec.ride-.13f),hub.z-.42f};
    }
    return attachment(car_,{spec.width*.20f,spec.height*.82f-spec.ride,-spec.length*.053f});
}
V3 VehicleArt::deformedPoint(const Damage& damage,V3 point) const {
    if (!damage.scarCount) return point;
    SurfaceMarks storage;
    const auto marks=visualMarks(std::span(damage.scars).first(damage.scarCount),storage);
    const V3 origin{0,0,carSpec(car_).massCenter()};
    return gfx::deformSurfacePoint(point+origin,marks)-origin;
}
Color VehicleArt::headlightTint() const {
    if (car_==productionCar || car_==CarClass::Ironwood57 || car_==CarClass::QuarryRs)
        return profile.headlightTint;
    return {.86f,.94f,1.f,1.f};
}
float VehicleArt::lampOutput(const Damage& damage,unsigned side,bool front) const {
    const auto panel=static_cast<CrashPart>(unsigned(front?CrashPart::LeftHeadlight:CrashPart::LeftTaillight)+side);
    if (damage.missing(panel)) return 0.f;
    if (!damage.scarCount) return 1.f;
    auto lens=front?headlamp(side):taillamp(side);
    lens.z+=carSpec(car_).massCenter();
    const float strain=rf::length(damage.dentAt(lens,.23f));
    return 1.f-.92f*rf::clamp((strain-.019f)*8.7f);
}
}
