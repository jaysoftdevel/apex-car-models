#include "vehicle_art.hpp"
#include "body_pack_asset.hpp"
#include "vehicle/contact_skin.hpp"
#include "installed_finishes.hpp"
#include "vehicle_shadow.hpp"
#include "scene/registration.hpp"
#include "scene/windshield_glass.hpp"
#include "scene/fitted_cockpit.hpp"
#include <frontier/platform.hpp>

#include <algorithm>
#include <cstring>
#include <stdexcept>
#include <type_traits>
#include <unordered_map>

namespace relay {
bool bodyPackAvailable(CarClass car) { return body_pack::available(car); }
std::optional<BodyPackBounds> bodyPackBounds(CarClass car,BodyPart slot,unsigned variant) {
    return body_pack::bounds(car,slot,variant);
}

namespace {
constexpr uint64_t parkedObject=1ull<<44;
constexpr unsigned firstLamp=unsigned(CrashPart::LeftHeadlight);
using vehicle_material::OpticalSurface;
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
    Color headlightTint;
    float speedometerTop=160.f*.44704f;
};
constexpr auto profile=ArtProfile{"LOD0/",{1.f,0.91f,0.76f,1.f},220.f / 3.6f};

void sealAlbedoMaps(jsd::SceneAsset& asset) {
    std::vector<std::optional<int>> sealed(asset.images.size());
    for (auto& material:asset.materials) {
        const int index=material.albedo;
        if (index<0) continue;
        auto& replacement=sealed.at(index);
        if (!replacement) {
            replacement=index;
            const auto& pixels=asset.images.at(index).rgba;
            bool hasAlpha=false;
            for (std::size_t channel=3u;channel<pixels.size() && !hasAlpha;channel+=4u)
                hasAlpha=pixels[channel]!=255u;
            if (hasAlpha) {
                // A shared packed map may use alpha for data. Preserve that source and
                // duplicate only the albedo of an image that actually needs repair.
                const bool shared=std::ranges::any_of(asset.materials,[&](const auto& other) {
                    return other.normal==index || other.orm==index || other.emissive==index;
                });
                if (shared) {
                    replacement=static_cast<int>(asset.images.size());
                    asset.images.push_back(asset.images.at(index));
                }
                auto& albedo=asset.images.at(*replacement).rgba;
                for (std::size_t channel=3u;channel<albedo.size();channel+=4u) albedo[channel]=255u;
            }
        }
        material.albedo=*replacement;
    }
}

jsd::SceneAsset loadVehicleAsset(CarClass car) {
    if (!playableCar(car) && !installedTraffic(car))
        throw std::invalid_argument("The requested vehicle is not in the active fleet");
    const auto path=rf::executableDirectory()/"assets"/"vehicles"/(std::string(vehicleAssetStem(car))+".glb");
    auto asset=jsd::loadGltf(path,{},jsd::MeshStorage::Indexed,jsd::GltfBudget::LargeIndexedGlb);
    sealAlbedoMaps(asset);
    // A player's registration belongs to their profile, independent of the catalog.
    constexpr unsigned playerPlateSeed=30u;
    scene_detail::finishRegistration(asset,playableCar(car)?playerPlateSeed:unsigned(car));
    body_pack::attach(asset,car);
    return asset;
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

std::span<const gfx::SurfaceMark> visualMarks(std::span<const PanelScar> scars,SurfaceMarks& storage,
                                               const VehicleFitment& fit,const CarSpec& car) {
    unsigned used=0;
    for (const auto& scar:scars) {
        const float depth=rf::length(scar.offset);
        if (depth<=1.e-6f) continue;
        V3 center=scar.center,travel=scar.travel;
        auto normal=scar.offset/depth;
        float radius=std::min(scar.radius,5.f);
        float abrasion=scar.abrasion;
        // Anchor on the original high-detail skin. Every LOD, shadow,
        // lamp and detached part then uses the same undeformed coordinates.
        if (abrasion>0.f) {
            const auto surface=vehicle_detail::contactSkin(fit,car,center,normal);
            if (scar.stroke()) {
                if (!surface) continue;
                // Follow the slope of a curved panel without inventing
                // connections through a hole or across a recessed grille.
                const float extent=radius-PanelScar::tip;
                if (extent>.018f) {
                    const auto from=vehicle_detail::contactSkin(fit,car,center-travel*extent,normal);
                    const auto to=vehicle_detail::contactSkin(fit,car,center+travel*extent,normal);
                    if (from && to && rf::distance((*from+*to)*.5f,*surface)<.043f) {
                        auto direction=*to-*from;
                        const float span=rf::length(direction);
                        if (span>extent && span<2.6f*extent) {
                            travel=direction/span;
                            normal=rf::normalized(normal-travel*rf::dot(normal,travel));
                            radius=.5f*span+PanelScar::tip;
                        }
                    }
                }
                // A fixed contact wears a finite patch of clearcoat. Keep
                // the saved endpoints exact and widen only its soft brush
                // footprint, up to 10 cm each way at full paint loss.
                radius+=.080f*abrasion*abrasion;
            } else if (!surface) abrasion=0.f;
            if (surface) center=*surface;
        }
        // Keep the solver's plastic displacement. Limit overlap so the
        // crease cannot invert the panel at the point of deepest crush.
        const float crush=scar.visualCrush();
        const float displacement=std::min(depth,radius*.435f);
        storage[used++]={center,normal*displacement,travel,radius,abrasion,crush};
    }
    return std::span(storage).first(used);
}

bool brittleSurface(const gfx::Material& material,std::string_view name) {
    return material.glassIOR>0.f || name=="Window" ||
           name.ends_with("lens") || name.ends_with("cover");
}

}

// One mipmapped set per resident vehicle, shared by every carbon part,
// variant and instance. No mesh copies or uploads when changing finishes.
struct VehicleArt::CarbonFinish {
    static constexpr int edge=64;
    struct Weave {
        std::array<unsigned char,edge*edge*4> color{},normal{},orm{};

        Weave() {
            // Four tows by four, each crossing over two and under two.
            // Yarn relief is underneath the clear resin, not geometry.
            std::array<float,edge*edge> height{};
            const auto byte=[](float v) { return static_cast<unsigned char>(rf::clamp(v)*255.f+.5f); };
            for (int y=0;y<edge;++y) for (int x=0;x<edge;++x) {
                constexpr int pitch=edge/4;
                const int i=y*edge+x;
                const int phase=(x/pitch+y/pitch)%4;
                const bool warp=phase<2;
                const auto local=[](int t) { return (float(t%pitch)+.5f)/float(pitch); };
                const float across=local(warp?x:y),along=local(warp?y:x);
                const float crown=std::sin(rf::pi*across);
                const float bridge=std::sin(.5f*rf::pi*(float(phase%2)+along));
                const float strand=std::cos(10.f*rf::pi*across);
                const float light=(warp?.56f:.38f)+.12f*crown+.13f*bridge+.034f*strand;
                height[i]=.6f*crown+.4f*bridge+.026f*strand;
                const auto k=i*4;
                color[k]=color[k+1]=color[k+2]=byte(light);
                orm[k]=byte(.86f+.14f*crown);
                orm[k+1]=byte((warp?.8f:.97f)-.15f*bridge);
                orm[k+2]=byte(.87f+.13f*bridge);
                color[k+3]=orm[k+3]=255;
            }
            const auto h=[&](int x,int y) { return height[(y+edge)%edge*edge+(x+edge)%edge]; };
            for (int y=0;y<edge;++y) for (int x=0;x<edge;++x) {
                const auto n=rf::normalized(V3{h(x-1,y)-h(x+1,y),h(x,y-1)-h(x,y+1),1.f});
                const auto k=(y*edge+x)*4;
                normal[k]=byte(.5f+.5f*n.x);
                normal[k+1]=byte(.5f+.5f*n.y);
                normal[k+2]=byte(.5f+.5f*n.z);
                normal[k+3]=255;
            }
        }
    };

    gfx::Renderer& renderer;
    gfx::Material surface;
    explicit CarbonFinish(gfx::Renderer& target):renderer(target) {}
    void upload() {
        static const Weave weave;
        const auto make=[&](auto& id,const auto& bytes,bool srgb) {
            jsd::RigidUpload::run([&]{ id=renderer.createTexture(edge,edge,bytes,srgb); });
        };
        make(surface.albedoTexture,weave.color,true);
        make(surface.normalTexture,weave.normal,false);
        make(surface.ormTexture,weave.orm,false);
        surface.albedo={.048f,.053f,.061f,1.f};
        surface.clearcoat=.88f;
        surface.clearcoatRoughness=.165f;
        surface.metallic=.38f;
        surface.roughness=.407f;
        surface.normalScale=.38f;
        surface.textureScale=62.5f; // 16 mm tile in local, metre-scaled UVs.
    }
    ~CarbonFinish() {
        for (auto id:{surface.albedoTexture,surface.normalTexture,surface.ormTexture})
            if (id.value)
                jsd::RigidUpload::run([&]{ renderer.destroyTexture(id); },jsd::RigidUpload::Kind::Release);
    }
};

VehicleArt::VehicleArt(gfx::Renderer& renderer,CarClass car)
    : VehicleArt(renderer,car,loadVehicleAsset(car)) {}

jsd::SceneAsset VehicleArt::prepareAsset(CarClass car) { return loadVehicleAsset(car); }

VehicleArt::VehicleArt(gfx::Renderer& renderer,CarClass car,jsd::SceneAsset asset)
    : renderer_(renderer),car_(car),fitment_(car,asset),
      driver_(alignCockpit(car,asset,fitment_)),
      windshieldCorners_(scene_detail::frontGlassCorners(asset,carSpec(car).massCenter())),
      rig_(asset),
      lamps_(readVehicleLamps(asset,carSpec(car).massCenter())),
      brakes_(readBrakeLenses(asset,carSpec(car).massCenter(),rig_)),
      internals_(renderer,carSpec(car),asset),
      model_(renderer,vehicle_shadow::withCasters(std::move(asset),fitment_.body().min.z,fitment_.body().max.z,playableCar(car)),
             profile.deferred,jsd::RigidTextureStorage::Compressed) {
    std::unordered_map<std::string,uint32_t> ids;
    std::unordered_map<std::string,std::array<unsigned,vehicleMeshLods>> occurrences;
    std::unordered_map<std::string,gfx::MeshId> paintSurfaces;
    std::array<std::array<bool,5>,vehicleMeshLods> core{};
    std::array<bool,vehicleMeshLods> cabins{};
    std::array<std::array<bool,4>,vehicleMeshLods> lampLiners{};
    std::array<std::array<bool,2>,vehicleMeshLods> centreStops{};
    for (const auto& source:model_.parts()) {
        const std::string_view name=source.nodeName;
        if (name==vehicle_shadow::shellNode) { shellCaster_=source.mesh; continue; }
        if (name==vehicle_shadow::tyreNode) { tyreCaster_=source.mesh; continue; }
        if (name.starts_with(body_pack::prefix)) {
            // Resident chassis extensions share one upload across the three
            // LODs. A choice is evaluated per instance, never on the asset.
            const auto key=body_pack::choice(name.substr(body_pack::prefix.size()));
            Part part;
            part.gpu=&source;
            part.inspectionMesh=source.continuation?lods_[0].back().inspectionMesh:source.mesh;
            part.id=ids.try_emplace(source.nodeName,static_cast<uint32_t>(ids.size())).first->second;
            part.identity=true;
            part.damageSpace=0u;
            part.slot=key.part;
            part.variant=key.variant;
            part.panel=key.panel;
            for (auto& level:lods_) level.push_back(part);
            hasBodyPack_=true;
            continue;
        }
        if (name.size()<6 || !name.starts_with("LOD") || name[3]<'0' || name[3]>'2' || name[4]!='/')
            throw std::runtime_error("Invalid vehicle GLB part name: "+source.nodeName);
        const auto level=unsigned(name[3]-'0');
        const auto group=name.substr(5);
        auto& part=lods_[level].emplace_back();
        part.gpu=&source;
        // A GLB may split paint or glass into several primitives with the
        // same name. Keep motion history distinct within each LOD and reuse
        // the corresponding ordinal when the visible LOD changes.
        if (source.continuation) {
            // Upload chunks of one primitive always move as a unit. They
            // must not consume extra IDs from the 256-slot vehicle range.
            const auto& parts=lods_[level];
            const auto& previous=parts.at(parts.size()-2u);
            part.id=previous.id;
            part.inspectionMesh=previous.inspectionMesh;
        } else {
            auto key=std::string(group)+"/"+source.materialName;
            part.inspectionMesh=source.mesh;
            // The cooker splits a continuous finish into 300k-triangle
            // primitives, then the uploader splits these again by byte size.
            // Keep one diagnostic tint per paint finish and panel across LODs.
            if (source.materialName.starts_with("Paint panel ") || source.materialName.starts_with("Paint atlas "))
                part.inspectionMesh=paintSurfaces.try_emplace(key,source.mesh).first->second;
            const auto ordinal=occurrences[key][level]++;
            key+="/"+std::to_string(ordinal);
            part.id=ids.try_emplace(key,static_cast<uint32_t>(ids.size())).first->second;
        }
        if (const auto panel=std::find_if(panelNames.begin(),panelNames.end(),[&](const auto& entry) {
                return group==entry.first;
            }); panel!=panelNames.end()) part.panel=panel->second;
        if (group=="cabin") cabins[level]=true;
        if ((group=="rear_deck" || group=="bumper_rear") && source.materialName=="Stop lens")
            centreStops[level][unsigned(group=="bumper_rear")]=true;
        const auto lamp=unsigned(part.panel)-firstLamp;
        if (lamp<lampLiners[level].size() && source.materialName=="Optical liner") lampLiners[level][lamp]=true;
        if (source.material.alphaMode==gfx::AlphaMode::Blend) {
            part.optics=vehicle_material::opticalSurface(group,source.materialName,car==CarClass::HondaPrelude);
        }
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
        // Every chassis-mounted mesh participates, including the cabin and
        // small instruments. Wheel/brake meshes use their suspended hubs.
        if (part.corner<0) {
            part.identity=source.transform.m==Mat4::identity().m;
            const auto inverse=rf::inverse(source.transform);
            const auto existing=std::find_if(chassisToPart_.begin(),chassisToPart_.end(),
                [&](const Mat4& basis) { return basis.m==inverse.m; });
            part.damageSpace=static_cast<unsigned>(existing-chassisToPart_.begin());
            if (existing==chassisToPart_.end()) chassisToPart_.push_back(inverse);
        }
    }
    if (hasBodyPack_) {
        carbon_=std::make_unique<CarbonFinish>(renderer_);
        carbon_->upload();
    }
    for (unsigned level=0;level<vehicleMeshLods;++level) {
        if (!std::ranges::all_of(core[level],[](bool present) { return present; }))
            throw std::runtime_error("Vehicle GLB has an incomplete body or wheel set");
        for (auto& part:lods_[level]) {
            if (part.optics==OpticalSurface::Solid) continue;
            const auto lamp=unsigned(part.panel)-firstLamp;
            const auto& liners=lampLiners[level];
            const bool backed=vehicle_material::cabinGlass(part.optics)?cabins[level]:
                (lamp<liners.size() && liners[lamp]) ||
                (part.panel==CrashPart::RearDeck && centreStops[level][0]) ||
                (part.panel==CrashPart::RearBumper && centreStops[level][1]);
            if (!backed) part.optics=OpticalSurface::Solid;
        }
    }
    // Some exported cars bake the windshield into a single opaque paint
    // atlas. Decide once per car, including the streaming LOD used at startup.
    // Switching LOD must never seal the driver's view for a few frames.
    if (playableCar(car_) && activeGlbCar(car_)) {
        const auto clearPane=[](const Part& part){ return part.optics==OpticalSurface::Windshield; };
        fittedCockpit_=!windshieldCorners_ || !std::ranges::any_of(lods_[0],clearPane) ||
                        !std::ranges::any_of(lods_[1],clearPane);
        if (fittedCockpit_) windshieldCorners_=scene_detail::fittedGlass(driver_.eyes,carSpec(car_).width);
    }
    internalIdBase_=static_cast<unsigned>(ids.size());
    constexpr unsigned available=256u-VehicleInternals::objectSlots-5u;
    if (internalIdBase_>available) {
        // Preserve the usual stable IDs on ordinary cars. On high-material
        // cars, co-moving surfaces share a previous model matrix. Node group
        // distinguishes independent wheels, suspended brakes and body panels.
        std::vector<const jsd::RigidModelPart*> motions;
        for (auto& level:lods_) for (auto& part:level) {
            const auto group=std::string_view(part.gpu->nodeName).substr(5);
            const auto match=std::find_if(motions.begin(),motions.end(),[&](const auto* other) {
                return std::string_view(other->nodeName).substr(5)==group &&
                    other->transform.m==part.gpu->transform.m;
            });
            part.id=static_cast<uint32_t>(match-motions.begin());
            if (match==motions.end()) {
                if (motions.size()>=available)
                    throw std::runtime_error("Vehicle GLB exceeds the independent moving-part ID range");
                motions.push_back(part.gpu);
            }
        }
        internalIdBase_=static_cast<unsigned>(motions.size());
    }
}
VehicleArt::~VehicleArt()=default;

bool VehicleArt::ProjectedSkin::matches(std::span<const PanelScar> current) const {
    // A car can be repaired, hit again or replaced at the same address.
    // Compare the active records, including direction and abrasion.
    static_assert(std::is_trivially_copyable_v<PanelScar>);
    return count==current.size() && (!count || std::memcmp(scars.data(),current.data(),current.size_bytes())==0);
}

std::span<const gfx::SurfaceMark> VehicleArt::ProjectedSkin::project(std::span<const PanelScar> current,
                                                                      const VehicleFitment& fit,const CarSpec& car) {
    if (!matches(current)) {
        used=visualMarks(current,marks,fit,car).size();
        std::copy(current.begin(),current.end(),scars.begin());
        count=current.size();
    }
    return std::span(marks).first(used);
}

// JSD splits a single primitive on upload. Prepare the material, pose and
// damage once, retaining every submission in order (including glass).
std::span<const VehicleArt::Part> VehicleArt::takePrimitive(std::span<const Part>& remaining) {
    std::size_t count=1;
    while (count<remaining.size() && remaining[count].gpu->continuation) ++count;
    const auto primitive=remaining.first(count);
    remaining=remaining.subspan(count);
    return primitive;
}

void VehicleArt::submitPrimitive(gfx::Draw& draw,std::span<const Part> primitive,uint64_t objectId) {
    for (const auto& chunk:primitive) {
        draw.mesh=chunk.gpu->mesh;
        draw.objectId=objectId+chunk.id;
        renderer_.submitGrouped(draw,chunk.inspectionMesh);
    }
}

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
    const bool generated=activeGlbCar(car_);
    if (part.variant && name.starts_with("Paint") && look.style.carbon(part.slot)) {
        // Carbon replaces only the selected skin. Keep bolts, intake
        // recesses, exhausts and the other panels on their own materials.
        auto fiber=carbon_->surface;
        fiber.doubleSided=material.doubleSided;
        fiber.surfaceWorld=false;
        fiber.castLocalShadow=false;
        vehicle_material::carbon(fiber,look.wetness,look.dirt);
        return fiber;
    } else if (generated && (name=="Satin exterior" || name=="Tyre")) {
        // An imported atlas can contain glass, paint, tread and the rim together.
        // Leave the authored albedo, normal and metallic/roughness response intact.
        material.wetness=rf::clamp(look.wetness);
        material.dust=rf::clamp(look.dirt);
    } else if (name.starts_with("Paint")) {
        auto pigment=vehicle_material::bodyPigment(name);
        auto color=look.paint;
        // A body pack reuses the actual shell material, so its paint,
        // refinish mask, flakes, coat, wetness and dirt follow the body.
        // Older cars with no tagged panel retain their factory swatch.
        if (part.variant && !pigment.imported && paintBase(look.style.paint)==factorySwatch)
            color=material.albedo;
        // The original painted-trim options use these same saved IDs. Their
        // legacy shading is only for cars without fitted geometry.
        const auto panel=hasBodyPack_?CrashPart::Count:part.panel;
        vehicle_material::installedPaint(material,color,look.style,panel,look.wetness,look.dirt,pigment,!look.npc);
        if (look.npc) vehicle_material::npcLacquer(material);
    } else if (name=="Satin alloy" || name=="Chrome") {
        const bool brushed=name=="Satin alloy";
        material.roughness=(brushed?.295f:.142f)+rf::clamp(look.dirt)*.145f;
        material.metallic=brushed?.82f:.96f;
        material.anisotropy=brushed?.42f:.12f;
        material.wetness=rf::clamp(look.wetness)*.29f;
        material.detail={355.f,brushed?.042f:.018f,.006f,.034f};
    } else if (name=="Tire") {
        vehicle_material::rubber(material,look.wetness,look.dirt);
    } else if (name=="Vinyl" || name=="Textured trim" || name=="Coated trim" || name.starts_with("Grille")) {
        vehicle_material::moldedTrim(material,name.starts_with("Grille"),look.wetness,look.dirt);
    } else if (name.starts_with("Carbon")) {
        vehicle_material::carbon(material,look.wetness,look.dirt);
    } else if (name=="Black leather" || name=="Seat cloth" || name=="Soft dash" ||
               name=="Steering rim" || name=="Cabin carpet") {
        vehicle_material::upholstery(material,name=="Seat cloth" || name=="Cabin carpet");
    } else if (name=="Window") {
        const bool front=part.optics==OpticalSurface::Windshield;
        const bool roof=part.optics==OpticalSurface::RoofGlass;
        const bool smokedCanopy=car_==CarClass::MeridianR6 && (roof || part.optics==OpticalSurface::SideGlass);
        material.albedo.a=front?.065f:roof?.27f:.15f;
        material.metallic=0.f;
        material.roughness=std::clamp(material.roughness,.083f,.13f);
        material.glassIOR=front?1.52f:1.50f;
        material.grazingOpacity=front?.073f:roof?.16f:.125f;
        material.glassReflectance=front?.039f:.046f;
        material.glassThickness=front?.0044f:.0038f;
        material.wetness=rf::clamp(look.wetness)*(front?.085f:.22f);
        // Keep clear panes transparent and let the reflected highlight respond
        // to the same moisture and surface contamination as the bodywork.
        const float haze=vehicle_material::lampCoverResponse(look.wetness,look.dirt,1.f).surfaceHaze;
        material.roughness+=.062f*haze;
        // Less water on the swept windscreen than the side and roof glass.
        const float beads=rf::clamp(look.wetness)*(front?.26f:1.f);
        material.detail={119.f,.018f*haze,.022f*beads,.13f*beads+.085f*haze};
        material.probeReflectionsOnly=true;
        if (smokedCanopy) {
            material.albedo.r*=.63f;
            material.albedo.g*=.67f;
            material.albedo.b*=.72f;
            material.albedo.a=roof?.40f:.235f;
            material.roughness=std::max(material.roughness,roof?.135f:.105f);
        }
        if (part.optics==OpticalSurface::SideGlass)
            vehicle_material::installedTint(material,look.style,part.panel==CrashPart::RearWindow);
        if (look.npc) vehicle_material::npcGlass(material,part.optics,part.panel==CrashPart::RearWindow);
    } else if (name=="Optical housing" || name=="Optical liner") {
        // Keep the bezel and opaque backing dark even when an exporter
        // shares emissive parameters with the surrounding lamp assembly.
        material.emissive={0,0,0,1};
        material.emissiveTexture={};
        material.probeReflectionsOnly=true;
    } else if (name=="Head projector" || name=="Head cover" || name=="Daytime ring") {
        const auto lamp=hasAuthoredLights()?Color{1,1,1,1}:headlightTint();
        const auto cover=vehicle_material::lampCoverResponse(look.wetness,look.dirt,lampOutput);
        const float circuit=look.damage?1.f-.61f*look.damage->engine:1.f;
        const float frontPower=look.headlight+look.frontLampFill;
        float output=0.f;
        if (name=="Head projector") {
            material.roughness=.17f;
            output=4.0f*frontPower*cover.transmission;
        } else if (name=="Daytime ring") {
            output=(.53f+2.10f*frontPower)*cover.transmission;
            material.temporalReactive=frontPower>.01f;
        } else {
            // Transparent polycarbonate keeps a small reflected highlight.
            // Scatter belongs on the cover and the projector supplies the core.
            output=0.f;
            material.roughness=std::clamp(material.roughness,.076f,.16f)+cover.surfaceHaze*.48f;
            material.probeReflectionsOnly=true;
            if (part.optics==OpticalSurface::HeadCover) {
                material.glassIOR=1.57f;
                material.glassReflectance=0.f;
                material.grazingOpacity=.043f;
                material.glassThickness=0.f;
            }
        }
        const float intensity=output*look.headlampGain*lampOutput*circuit;
        material.emissive={intensity*lamp.r,intensity*lamp.g,intensity*lamp.b,1};
    } else if (name=="Glassport registration" || name=="Registration light") {
        const float power=look.headlight*(1.f-.46f*rf::clamp(look.dirt));
        const float flux=(name=="Registration light"?1.24f:.29f)*power;
        material.emissive={flux*.89f,flux*.955f,flux,1.f};
        material.wetness=.12f*rf::clamp(look.wetness);
        material.dust=.52f*rf::clamp(look.dirt);
    } else if (name=="Tail lens") {
        // A red core should remain distinguishable from the brake and
        // indicator optics after the display shoulder compresses highlights.
        const float intensity=(.88f*look.headlight*look.tailLampGain+look.rearLampFill+
            (rig_.separateStopCells()?0.f:2.18f*look.brake*look.brakeLampGain*brakeGlowGain))*lampOutput;
        material.temporalReactive=look.brake>.01f;
        material.emissive={intensity,intensity*.017f,intensity*.006f,1};
    } else if (name=="Stop lens") {
        const float intensity=2.40f*look.brake*look.brakeLampGain*brakeGlowGain*lampOutput;
        material.temporalReactive=look.brake>.01f;
        material.emissive={intensity,intensity*.044f,intensity*.018f,1};
    } else if (name=="Indicator lens") {
        const unsigned side=part.panel==CrashPart::RightHeadlight || part.panel==CrashPart::RightTaillight?1u:0u;
        const float gain=look.npc?8.2f*look.indicatorVisibility:5.3f;
        const float intensity=(look.indicators&(1u<<side))?gain*lampOutput:0.f;
        material.emissive={intensity,intensity*.31f,intensity*.018f,1.f};
        material.temporalReactive=true;
        material.doubleSided=true;
    } else if (name=="Reverse lens") {
        const float intensity=look.reverse?2.4f*lampOutput:0.f;
        material.emissive={intensity,intensity*.84f,intensity*.59f,1};
    } else if (name=="Wheel spokes" || name=="Wheel lips" || name=="Wheel barrels" || name=="Brake steel") {
        const bool rotor=name=="Brake steel";
        const bool lip=name=="Wheel lips";
        material.anisotropy=rotor?.63f:lip?.48f:.28f;
        const float dust=rf::clamp(look.dirt);
        if (rotor || lip) {
            material.roughness=(rotor?.365f:.216f)+.11f*dust;
            material.metallic=rotor?.82f:.90f;
        }
        material.detail=rotor?gfx::MaterialDetail{310.f,.035f,.008f,.080f}:
            gfx::MaterialDetail{260.f,.040f,.009f,.044f};
        material.dust=look.dirt*(rotor?.17f:.24f);
        material.wetness=look.wetness*.16f;
        if (!rotor) {
            vehicle_material::installedRims(material,look.style);
            material.clearcoatRoughness=(lip?.14f:.205f)+.09f*dust;
            material.probeReflectionsOnly=true;
        }
    }
    if (hasAuthoredLights()) {
        // Only the lens material uses display-space gains. Scene illumination
        // uses the same bank and switching state as the scene lights.
        using Kind=VehicleLampKind;
        const auto kind=(name=="Head projector" || name=="Daytime ring" || name=="Head cover")?Kind::Head:
            (name=="Tail lens" || name=="Stop lens" || name=="Tail cover")?Kind::Tail:
            name=="Reverse lens"?Kind::Reverse:name=="Indicator lens"?
                (part.panel==CrashPart::LeftHeadlight || part.panel==CrashPart::RightHeadlight?
                    Kind::FrontSignal:Kind::RearSignal):Kind::Count;
        if (kind!=Kind::Count) {
            const unsigned side=part.panel==CrashPart::RightHeadlight || part.panel==CrashPart::RightTaillight?1u:0u;
            const bool high=part.panel==CrashPart::RearDeck || part.panel==CrashPart::RearBumper;
            const auto circuit=name=="Head projector"?LensCircuit::Projector:
                name=="Daytime ring"?LensCircuit::Guide:name=="Tail lens"?LensCircuit::Tail:
                name=="Stop lens"?(high?LensCircuit::HighStop:LensCircuit::Brake):LensCircuit::Combined;
            const auto color=rig_.lens(kind,side,{look.headlight>0.f,look.brake>0.f,look.reverse,look.indicators},circuit);
            const auto power=std::max({material.emissive.r,material.emissive.g,material.emissive.b});
            material.emissive={power*color.r,power*color.g,power*color.b,1.f};
        } else if (name=="Registration light" || name=="Glassport registration") {
            material.emissive={0,0,0,1};
        }
    }
    const bool rearCover=part.optics==OpticalSurface::TailCover;
    if (name=="Tail lens" || name=="Stop lens" || name=="Reverse lens" || rearCover) {
        const bool reversing=name=="Reverse lens";
        const auto cover=vehicle_material::lampCoverResponse(look.wetness,look.dirt,lampOutput);
        const float haze=rf::clamp(cover.surfaceHaze*2.f);
        material.emissive.r*=cover.transmission;
        material.emissive.g*=cover.transmission;
        material.emissive.b*=cover.transmission;
        material.metallic=0.f;
        material.roughness=rf::mix(rearCover?.135f:.32f,rearCover?.38f:.51f,haze);
        material.clearcoat=rearCover?.82f:.55f;
        material.clearcoatRoughness=rf::mix(.131f,.36f,haze);
        material.thinTransmission=(rearCover?.19f:.40f)*lampOutput;
        material.subsurfaceRadius=rearCover?.0032f:.006f;
        material.subsurfaceColor=reversing?Color{.87f,.90f,1.f,1.f}:Color{1.f,.091f,.028f,1.f};
        // A polished outer cover makes a stable dielectric highlight, and the
        // inner optic carries the broader microprism reflection and lamp color.
        material.probeReflectionsOnly=true;
        if (rearCover) {
            material.glassIOR=1.49f;
            material.glassReflectance=.016f;
            material.grazingOpacity=.16f;
            material.glassThickness=0.f;
        } else {
            material.detail={176.f,.022f,.071f,.19f};
            material.anisotropy=.16f;
        }
    }
    // Let only backed panes and lenses transmit. Texture and vertex alpha cannot
    // cut holes in a solid panel, even when the imported material is marked Mask or Blend.
    if (part.optics==OpticalSurface::HeadCover || rearCover) {
        // A tinted shell is a dielectric, not a luminous panel. Both faces
        // of a closed polycarbonate shell can project onto the same LED.
        material.albedo.a=std::min(material.albedo.a,rearCover?.14f:.08f);
        material.emissive={0,0,0,1};
        material.emissiveTexture={};
    }
    if (part.optics==OpticalSurface::Solid) vehicle_material::seal(material);
    else material.albedoTexture={}; // The pane's authored tint controls transmission uniformly.
    return material;
}

void VehicleArt::drawAuthoredLights(const Mat4& pose,VehicleLampState state,uint64_t instance,
                                    float rearFade,float frontFade,float rearReach,float beamScattering,
                                    float trafficBeamLimit) const {
    if (!hasAuthoredLights()) return;
    const auto chassis=pose*rf::compose({0,0,-carSpec(car_).massCenter()});
    for (size_t i=0;i<rig_.size();++i) {
        auto light=rig_.rendered(i,chassis,state,instance!=0,rearFade,frontFade,rearReach);
        if (light.intensity<=0.f || light.color.r+light.color.g+light.color.b<=0.f) continue;
        // Room previews have no weather. In the world, follow atmospheric
        // density just as a generated projector would. Full-strength KHR
        // volume scattering bleaches the light guides when seen head-on.
        if (light.spotPattern==gfx::SpotPattern::LowBeam || light.spotPattern==gfx::SpotPattern::TrafficLowBeam)
            light.fogScattering=rf::clamp(beamScattering);
        if (instance && trafficBeamLimit>0.f) {
            if (light.spotPattern==gfx::SpotPattern::TrafficLowBeam)
                light.radius=light.radius>0.f?std::min(light.radius,trafficBeamLimit):trafficBeamLimit;
            light.castShadow=false;
            light.contactShadowReach=light.fogScattering=0.f;
        }
        light.shadowId=(1ull<<61)|(instance<<24)|uint64_t(i+1);
        renderer_.light(light);
    }
}

unsigned VehicleArt::draw(const Mat4& pose,const VehicleLook& requestedLook,std::span<const Wheel> wheels,float distance,
                      uint64_t objectId,bool priority,unsigned detail,const VehicleStructureView* view) {
    const bool distantNpc=requestedLook.npc && !priority && distance>154.f;
    // At this range the normal draw drops both shadow and reflection
    // contributions. A hidden vehicle needs only its LOD for lamp spill.
    if (distantNpc && !requestedLook.drawInCamera && !requestedLook.stableShadow)
        return vehicleLod(distance,priority,detail);
    const auto& car=carSpec(car_);
    // Give nearby rivals and traffic the same reflective finish as the player's
    // car. Fall back to the local probes when a car is small in the frame.
    const bool hero=priority && !requestedLook.npc && requestedLook.drawInCamera;
    const bool screenPaint=(priority || distance<24.f) && requestedLook.drawInCamera &&
        renderer_.settings().effective.reflections>=(hero?gfx::Quality::Medium:gfx::Quality::High);
    const int textureEdge=priority || distance<24.f?4096:distance<70.f?512:256;
    if (requestedLook.drawInCamera) model_.requestTextures(textureEdge,distance*(priority?.30f:1.f));
    auto look=requestedLook;
    look.style.paint=vehiclePaint(look.style.paint,look.npc);
    look.paint=paintColor(look.style.paint,look.paint,car.defaultPaint);
    const auto chassis=pose*rf::compose({0,0,-car.massCenter()});
    unsigned lod=vehicleLod(distance,priority,detail);
    if (lod==0u && !profile.deferred.empty()) {
        bool ready=true;
        for (const auto& part:lods_[0])
            ready=renderer_.requestMesh(part.gpu->mesh,distance*(priority?.30f:1.f)) && ready;
        if (!ready) lod=1;
    }
    const auto missing=look.damage?look.damage->missingParts():0u;
    bool showStarterBay=false;
    const bool gritline=vehicleCalibrationFamily(car_)==CarClass::ClassicHatchback;
    if (gritline && missing && view && look.drawInCamera) {
        const rf::VisibilityBounds hoodOpening{{0.f,.13f,1.35f},{.79f,.24f,.59f}};
        const rf::VisibilityBounds bumperOpening{{0.f,-.19f,1.80f},{.76f,.19f,.17f}};
        showStarterBay=((missing&crashPart(CrashPart::Hood)) && view->sees(chassis,hoodOpening,{0,1,0})) ||
            ((missing&crashPart(CrashPart::FrontBumper)) && view->sees(chassis,bumperOpening,{0,0,1}));
    }
    std::span<const gfx::SurfaceMark> marks;
    if (look.damage && look.damage->scarCount) {
        const auto scars=std::span(look.damage->scars).first(look.damage->scarCount);
        marks=skin_.project(scars,fitment_,car);
    }
    auto& marksBySpace=exteriorScratch_;
    marksBySpace.assign(marks.empty()?0u:chassisToPart_.size(),gfx::SurfaceDamageId{});
    const auto chassisMarks=damageMarks(marks,0u);
    if (!marks.empty()) marksBySpace[0]=chassisMarks;

    // A crushed shell carries the interior with it. Paint transfer
    // remains on the exterior, even directly against a trim panel.
    SurfaceMarks structure;
    unsigned dents=0;
    for (auto mark:marks) if (rf::dot(mark.offset,mark.offset)>1.e-6f) {
        mark.abrasion=0.f;
        structure[dents++]=mark;
    }
    const auto interior=std::span(structure).first(dents);
    auto& interiorSpaces=interiorScratch_;
    interiorSpaces.assign(dents?chassisToPart_.size():0u,gfx::SurfaceDamageId{});

    std::array<Mat4,4> hubs{},rotating{};
    std::array<bool,4> exposedHubs{};
    std::array<float,4> tireSag{};
    const auto up=rf::transformVector(pose,{0,1,0});
    for (unsigned i=0;i<4;++i) {
        const auto mount=car.wheelMount(i);
        const float rest=car.ride+wheelMountHeight-car.radius(i<2);
        Wheel wheel{};
        wheel.springLength=rest;
        if (!wheels.empty()) wheel=wheels[i];
        auto hub=mount-V3{0,wheel.springLength,0};
        // A worn tread reduces grip but cannot bend a hub. Only deform a
        // wheel where the saved impact actually crushed its wheel well.
        const auto well=hub+V3{0,.42f*car.radius(i<2),car.massCenter()};
        const float twist=look.damage && !marks.empty()?
            rf::clamp((rf::length(look.damage->dentAt(well,.42f))-.018f)*6.f):0.f;
        if (twist>0.f) {
            // Shift a damaged suspension towards its crushed wheel well while
            // retaining ground clearance and the physical tire contact shape.
            const auto offset=gfx::deformSurfacePoint(well,marks)-well;
            hub=hub+V3{rf::clamp(offset.x*.52f,-.15f,.15f),rf::clamp(offset.y*.18f,-.045f,.045f),
                rf::clamp(offset.z*.52f,-.16f,.16f)}*twist;
        }
        tireSag[i]=wheel.deflection;
        const float cosine=rf::dot(up,wheel.normal);
        if (wheel.grounded && cosine>.30f && wheel.normal.y>.34f) {
            // Compress only the display tyre. Lower its hub by the same
            // distance so neither the split LOD nor a crushed wing lifts it.
            tireSag[i]=std::max(wheel.deflection,fitment_.wheel(i).minimumSag[lod]);
            const auto displacement=hub-(mount-V3{0,wheel.springLength,0});
            hub.y-=(tireSag[i]-wheel.deflection+
                    rf::dot(rf::transformVector(pose,displacement),wheel.normal))/cosine;
        }
        hubs[i]=pose*rf::compose(hub)*turn({0,1,0},wheel.steer);
        if (twist>0.f) hubs[i]=hubs[i]*turn({0,0,1},(i%2?.19f:-.19f)*twist);
        rotating[i]=hubs[i]*turn({1,0,0},wheel.angle);
        const auto wheelPart=static_cast<CrashPart>(unsigned(CrashPart::LeftFrontWheel)+i);
        if (view && look.drawInCamera && (missing&crashPart(wheelPart))) {
            const float radius=car.radius(i<2);
            exposedHubs[i]=view->sees(hubs[i],{{},{.12f,radius*.66f,radius*.66f}},{i%2?1.f:-1.f,0,0});
        }
    }
    // Keep the sun silhouette independent of wheel spin, streaming and the
    // camera's LOD. Detached large panels must leave holes in the silhouette.
    constexpr auto majorPanels=crashPart(CrashPart::Hood)|crashPart(CrashPart::RearDeck)|
        crashPart(CrashPart::FrontBumper)|crashPart(CrashPart::RearBumper);
    const bool stable=look.stableShadow && shellCaster_.value && tyreCaster_.value &&
        renderer_.settings().effective.shadows!=gfx::Quality::Off;
    const bool solidBody=stable && !(missing&majorPanels);
    if (stable) {
        gfx::Draw caster;
        caster.drawInCamera=caster.captureInProbes=caster.captureInReflections=false;
        // The same closed silhouette goes into each selected streetlight
        // map. Detailed visible panels must never cast on top of it.
        caster.material.castLocalShadow=true;
        caster.material.receiveShadow=false;
        const auto first=objectId+internalIdBase_+VehicleInternals::objectSlots;
        caster.mesh=tyreCaster_;
        for (unsigned i=0;i<hubs.size();++i) {
            if (missing&crashPart(static_cast<CrashPart>(unsigned(CrashPart::LeftFrontWheel)+i))) continue;
            const float diameter=2.f*car.radius(i<2);
            caster.modelMatrix=hubs[i]*rf::compose({},{},{car.tread(i<2)*.94f,diameter,diameter});
            caster.objectId=first+i;
            renderer_.submit(caster);
        }
        if (solidBody) {
            caster.mesh=shellCaster_;
            caster.modelMatrix=chassis;
            caster.objectId=first+4u;
            caster.surfaceDamage={chassisMarks,false};
            renderer_.submit(caster);
        }
    }
    std::array<float,4> lamps{1.f,1.f,1.f,1.f};
    if (look.damage && (missing || look.damage->scarCount)) {
        for (unsigned i=0;i<lamps.size();++i) lamps[i]=lampOutput(*look.damage,i%2,i<2,lod);
    }
    constexpr std::array<unsigned,10> numeralSegments{0x3f,0x06,0x5b,0x4f,0x66,0x6d,0x7d,0x07,0x7f,0x6f};
    constexpr std::array<unsigned,3> digitPlace{100,10,1};
    const auto speed=unsigned(rf::clamp(look.speed*3.6f+.5f,0.f,999.f));
    std::optional<Mat4> steering;
    const bool glossy=glossyPaint(look.style.paint);
    std::span<const Part> remaining=lods_[lod];
    while (!remaining.empty()) {
        const auto primitive=takePrimitive(remaining);
        const auto& part=primitive.front();
        if (!part.selected(look.style)) continue;
        if (part.speedPlace>=0) {
            const unsigned place=digitPlace[unsigned(part.speedPlace)];
            if (place>1 && speed<place) continue;
            const auto mask=numeralSegments[(speed/place)%10u];
            if (!(mask & (1u<<part.speedSegment))) continue;
        }
        const bool panelMissing=part.panel!=CrashPart::Count && (missing&crashPart(part.panel));
        if (panelMissing && (part.corner<0 || part.rotates || !exposedHubs[unsigned(part.corner)])) continue;
        const auto group=std::string_view(part.gpu->nodeName).substr(5);
        const bool starterBay=gritline && group=="engine_bay";
        if (starterBay && !showStarterBay) continue;
        const auto panel=unsigned(part.panel);
        float lamp=1.f;
        if (panel>=firstLamp && panel<firstLamp+lamps.size()) lamp=lamps[panel-firstLamp];
        if (part.panel==CrashPart::RearDeck) lamp=(lamps[2]+lamps[3])*.5f;
        gfx::Draw draw;
        draw.material=finish(part,look,lamp);
        const auto& name=part.gpu->materialName;
        const bool appendage=part.variant || (hero && (group=="wing" || group=="wing_strut" || group.starts_with("mirror")));
        // The hull generator excludes these silhouettes. Let them follow
        // their animated poses without casting a second copy of the body.
        if (part.corner>=0?stable:(solidBody && !appendage)) draw.material.castShadow=false;
        else if (stable && draw.material.castShadow) draw.material.castLocalShadow=true;
        const bool importedPaint=name.starts_with("Paint atlas ") || name.starts_with("Paint panel ");
        const bool painted=name.starts_with("Paint") && !importedPaint;
        const bool atlas=activeGlbCar(car_) && (name=="Satin exterior" || importedPaint);
        auto& surface=draw.material;
        if (hero && (painted || atlas)) surface.receiveShadow=true;
        if (hero && name=="Window") {
            surface.glassReflectance=std::min(.075f,surface.glassReflectance*1.24f);
            surface.grazingOpacity=std::min(.32f,surface.grazingOpacity*1.18f);
        }
        if (screenPaint && ((painted && glossy && surface.clearcoat>.48f && surface.clearcoatRoughness<.36f) ||
            (hero && ((atlas && glossy) || name=="Chrome" || name=="Satin alloy"))))
            surface.probeReflectionsOnly=false;
        if (panelMissing || starterBay || distantNpc) {
            draw.material.castShadow=false;
            draw.material.castLocalShadow=false;
            draw.captureInReflections=false;
        }
        draw.captureInProbes=false;
        draw.drawInCamera=look.drawInCamera;
        if (part.corner>=0) {
            const unsigned corner=unsigned(part.corner);
            draw.modelMatrix=part.rotates?rotating[corner]:hubs[corner];
            if (!wheels.empty() && (part.gpu->materialName=="Tire" || part.gpu->materialName=="Tyre"))
                draw.tireContact={car.radius(corner<2),tireSag[corner]};
        } else draw.modelMatrix=part.identity?chassis:chassis*part.gpu->transform;
        if (group=="steering" && look.steering!=0.f) {
            if (!steering) {
                const auto rotation=turn({0,0,1},steeringWheelAngle(look.steering));
                steering=driver_.rim?driver_.rim->fromPlane*rotation*driver_.rim->toPlane:rotation;
            }
            draw.modelMatrix=*draw.modelMatrix * *steering;
        } else if ((group=="wing" || group=="wing_strut") && car.aero.activeRearWing) {
            const float deployment=rf::clamp(look.spoilerDeployment);
            draw.modelMatrix=chassis*rf::compose({0,.087f*deployment,0})*part.gpu->transform;
            if (group=="wing") draw.modelMatrix=*draw.modelMatrix*turn({1,0,0},.20f*deployment);
        } else if (group=="speedometer" || group=="tachometer") {
            const float amount=group=="speedometer"?look.speed/profile.speedometerTop:look.rpm/8000.f;
            draw.modelMatrix=*draw.modelMatrix*turn({0,0,1},rf::pi*(-.25f+1.5f*rf::clamp(amount)));
        }
        const bool exterior=part.variant || group=="body" || group=="window_roof" || part.panel!=CrashPart::Count;
        const auto partDamage=exterior?partMarks(part,marks,marksBySpace):partMarks(part,interior,interiorSpaces);
        draw.surfaceDamage={partDamage,partDamage.value!=0u && brittleSurface(draw.material,part.gpu->materialName)};
        submitPrimitive(draw,primitive,objectId);
    }
    if (missing && view && look.drawInCamera) {
        if (dents && !interiorSpaces[0].value) interiorSpaces[0]=damageMarks(interior,0u);
        internals_.draw(chassis,*view,missing,objectId+internalIdBase_,dents?interiorSpaces[0]:gfx::SurfaceDamageId{});
    }
    return lod;
}

bool VehicleArt::requestParked(float distance,unsigned detail) {
    if (vehicleLod(distance,true,detail)!=0u || profile.deferred.empty()) return true;
    bool ready=true;
    for (const auto& part:lods_[0])
        ready=renderer_.requestMesh(part.gpu->mesh,distance) && ready;
    return ready;
}

void VehicleArt::preloadParked(float distance,unsigned detail) {
    if (vehicleLod(distance,true,detail)!=0u || profile.deferred.empty()) return;
    std::vector<gfx::MeshId> meshes;
    meshes.reserve(lods_[0].size());
    for (const auto& part:lods_[0]) meshes.push_back(part.gpu->mesh);
    renderer_.preloadMeshes(meshes);
}

void VehicleArt::park(float distance,const VehicleLook& look,float rideOffset,unsigned detail,const VehicleStructureView* view) {
    std::array<Wheel,4> wheels{};
    const auto& car=carSpec(car_);
    for (unsigned i=0;i<wheels.size();++i)
        wheels[i].springLength=car.ride+rideOffset+wheelMountHeight-car.radius(i<2);
    const auto pose=rf::compose({0,car.ride+rideOffset,car.massCenter()});
    drawAuthoredLights(pose,{look.headlight>0.f,look.brake>0.f,look.reverse,look.indicators},0);
    draw(pose,look,wheels,distance,parkedObject,true,detail,view);
}

void VehicleArt::fragment(const Mat4& pose,CrashPart panel,V3 pivot,std::span<const PanelScar> scars,Color paint,
                          const BodyStyle& style,uint64_t id) {
    const VehicleLook look{paintColor(style.paint,paint,carSpec(car_).defaultPaint),style};
    const bool wheel=(crashPart(panel)&wheelCrashParts)!=0;
    if (wheel) scars={};
    SurfaceMarks storage;
    const auto marks=visualMarks(scars,storage,fitment_,carSpec(car_));
    auto& marksBySpace=exteriorScratch_;
    marksBySpace.assign(marks.empty()?0u:chassisToPart_.size(),gfx::SurfaceDamageId{});
    const auto chassisMarks=damageMarks(marks,0u);
    if (!marks.empty()) marksBySpace[0]=chassisMarks;
    const auto chassis=wheel?pose:pose*rf::compose(pivot*-1.f);
    std::span<const Part> remaining=lods_[1];
    while (!remaining.empty()) {
        const auto primitive=takePrimitive(remaining);
        const auto& part=primitive.front();
        if (!part.selected(style) || part.panel!=panel || (part.corner>=0 && !part.rotates)) continue;
        gfx::Draw draw;
        draw.material=finish(part,look,0.f);
        draw.modelMatrix=(wheel || part.identity)?chassis:chassis*part.gpu->transform;
        draw.captureInProbes=false;
        const auto partDamage=partMarks(part,marks,marksBySpace);
        draw.surfaceDamage={partDamage,partDamage.value!=0u && brittleSurface(draw.material,part.gpu->materialName)};
        submitPrimitive(draw,primitive,id);
    }
}

V3 VehicleArt::deformedPoint(const Damage& damage,V3 point) const {
    if (!damage.scarCount) return point;
    const auto scars=std::span(damage.scars).first(damage.scarCount);
    const V3 origin{0,0,carSpec(car_).massCenter()};
    // Lamp strips query many endpoints after draw. A different instance
    // or a light-only pass may have no matching projection.
    if (skin_.matches(scars))
        return gfx::deformSurfacePoint(point+origin,std::span(skin_.marks).first(skin_.used))-origin;
    SurfaceMarks storage;
    const auto marks=visualMarks(scars,storage,fitment_,carSpec(car_));
    return gfx::deformSurfacePoint(point+origin,marks)-origin;
}
Color VehicleArt::headlightTint() const {
    if (activeGlbCar(car_)) {
        const auto& lamps=vehicleEntry(car_).lamps;
        for (unsigned side=0;side<2;++side) {
            const auto& source=lamps[side];
            if (source.gain>0.f) return {source.r,source.g,source.b,1.f};
        }
    }
    if (car_==CarClass::HondaPrelude || car_==CarClass::ClassicHatchback || car_==CarClass::Ironwood57 || car_==CarClass::QuarryRs ||
        car_==CarClass::GritlineVan || car_==CarClass::GritlinePickup)
        return profile.headlightTint;
    if (trafficVariant(car_)) return {1.f,.965f,.91f,1.f};
    return {.93f,.966f,1.f,1.f};
}
float VehicleArt::lampOutput(const Damage& damage,unsigned side,bool front,unsigned level) const {
    const auto panel=static_cast<CrashPart>(unsigned(front?CrashPart::LeftHeadlight:CrashPart::LeftTaillight)+side);
    if (damage.missing(panel)) return 0.f;
    if (!damage.scarCount) return 1.f;
    auto lens=lamp(front?VehicleLampKind::Head:VehicleLampKind::Tail,side,level).position;
    lens.z+=carSpec(car_).massCenter();
    const float strain=rf::length(damage.dentAt(lens,.23f));
    return 1.f-.92f*rf::clamp((strain-.019f)*8.7f);
}
}
