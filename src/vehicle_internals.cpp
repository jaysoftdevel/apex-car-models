#include "vehicle_internals.hpp"
#include <jsd/rigid_upload.hpp>

#include <algorithm>
#include <limits>
#include <string_view>

namespace relay {
namespace gfx=rf::gfx;
namespace {

enum class Structure { Bay, Fascia, Sill, Lamp };
struct Panel {
    CrashPart detached;
    std::string_view node;
    Structure structure;
    V3 across,up,out;
    float recess;
};

constexpr V3 x{1,0,0},y{0,1,0},z{0,0,1};
constexpr std::array panels{
    Panel{CrashPart::Hood,"LOD1/hood_trim",Structure::Bay,x,{0,0,-1},y,.120f},
    Panel{CrashPart::RearDeck,"LOD1/rear_deck",Structure::Bay,x,{0,0,-1},y,.105f},
    Panel{CrashPart::FrontBumper,"LOD1/bumper_front",Structure::Fascia,x,y,z,.152f},
    Panel{CrashPart::RearBumper,"LOD1/bumper_rear",Structure::Fascia,{-1,0,0},y,{0,0,-1},.138f},
    Panel{CrashPart::LeftSkirt,"LOD1/skirt_neg",Structure::Sill,z,y,{-1,0,0},.046f},
    Panel{CrashPart::RightSkirt,"LOD1/skirt_pos",Structure::Sill,{0,0,-1},y,x,.046f},
    Panel{CrashPart::LeftHeadlight,"LOD1/headlamp_neg",Structure::Lamp,x,y,z,.070f},
    Panel{CrashPart::RightHeadlight,"LOD1/headlamp_pos",Structure::Lamp,x,y,z,.070f},
    Panel{CrashPart::LeftTaillight,"LOD1/taillamp_neg",Structure::Lamp,{-1,0,0},y,{0,0,-1},.062f},
    Panel{CrashPart::RightTaillight,"LOD1/taillamp_pos",Structure::Lamp,{-1,0,0},y,{0,0,-1},.062f}
};

constexpr Color liner{.057f,.065f,.076f,1}, steel{.20f,.22f,.24f,1}, zinc{.34f,.37f,.40f,1};
constexpr Color coating{.100f,.120f,.134f,1}, copper{.29f,.19f,.095f,1}, rubber{.031f,.039f,.046f,1};

V3 absolute(V3 v) { return {std::abs(v.x),std::abs(v.y),std::abs(v.z)}; }
V3 position(const Panel& panel,V3 v) { return panel.across*v.x+panel.up*v.y+panel.out*v.z; }

struct Bounds {
    V3 lower{std::numeric_limits<float>::max(),std::numeric_limits<float>::max(),std::numeric_limits<float>::max()};
    V3 upper=lower*-1.f;

    void include(V3 v) {
        lower={std::min(lower.x,v.x),std::min(lower.y,v.y),std::min(lower.z,v.z)};
        upper={std::max(upper.x,v.x),std::max(upper.y,v.y),std::max(upper.z,v.z)};
    }
    rf::VisibilityBounds box() const { return {(lower+upper)*.5f,(upper-lower)*.5f}; }
};

void triangle(std::vector<gfx::Vertex>& out,const Panel& panel,V3 a,V3 b,V3 c,Color tint) {
    a=position(panel,a);
    b=position(panel,b);
    c=position(panel,c);
    const auto normal=rf::normalized(rf::cross(b-a,c-a));
    if (rf::dot(normal,normal)<.5f) return;
    out.insert(out.end(),{{a,normal,tint},{b,normal,tint},{c,normal,tint}});
}

enum class Shape { Box, Round };

void hardware(std::vector<gfx::Vertex>& out,const Panel& panel,V3 center,V3 dimensions,Color tint,
              Shape shape=Shape::Box) {
    static const auto blocks=gfx::makeBox();
    static const auto rounds=gfx::makeCylinder(10);
    const auto orient=[shape](V3 v) { return shape==Shape::Round?V3{v.x,-v.z,v.y}:v; };
    for (const auto& source:shape==Shape::Round?rounds:blocks) {
        auto vertex=source;
        const auto p=orient(source.p);
        vertex.p=position(panel,center+V3{p.x*dimensions.x,p.y*dimensions.y,p.z*dimensions.z});
        vertex.n=position(panel,orient(source.n));
        vertex.c=tint;
        out.push_back(vertex);
    }
}

std::vector<V3> panelSamples(const jsd::SceneAsset& asset,const CarSpec& car,const Panel& panel,
                             std::span<const Mat4> transforms) {
    std::vector<V3> samples;
    for (std::size_t i=0;i<asset.nodes.size();++i) {
        const auto& node=asset.nodes[i];
        if (node.name!=panel.node) continue;
        for (const int mesh:node.meshes) for (const auto& vertex:asset.meshes.at(mesh).vertices) {
            const auto v=rf::transformPoint(transforms[i],vertex.p);
            // Some fascias include underfloor trim stretching to the other axle.
            // Fit only the end of the chassis where the missing fascia opens.
            if (panel.structure==Structure::Fascia && v.z*panel.out.z<car.length*.23f) continue;
            samples.push_back({rf::dot(v,panel.across),rf::dot(v,panel.up),rf::dot(v,panel.out)});
        }
    }
    return samples;
}

std::vector<V3> outline(std::span<const V3> samples,V3 center,V3 extents) {
    std::vector<V3> rim;
    constexpr unsigned sectors=16;
    for (unsigned i=0;i<sectors;++i) {
        const float angle=2.f*rf::pi*float(i)/float(sectors);
        const float across=std::cos(angle)/extents.x,up=std::sin(angle)/extents.y;
        const auto score=[&](V3 v) {
            return (v.x-center.x)*across+(v.y-center.y)*up;
        };
        auto best=samples.front();
        float furthest=score(best);
        for (const auto point:samples) {
            const float distance=score(point);
            if (distance>furthest+1e-5f || (std::abs(distance-furthest)<=1e-5f && point.z>best.z)) {
                furthest=distance;
                best=point;
            }
        }
        if (rim.empty() || rf::length(best-rim.back())>.006f) rim.push_back(best);
    }
    if (rim.size()>2 && rf::length(rim.front()-rim.back())<=.006f) rim.pop_back();
    return rim;
}

CrashPart engineCover(const CarSpec& car) {
    const bool front=car.stats?car.stats->position=="front" || car.stats->position=="dual":car.frontWeight>=.49f;
    return front?CrashPart::Hood:CrashPart::RearDeck;
}

std::vector<gfx::Vertex> fittedStructure(const jsd::SceneAsset& asset,const CarSpec& car,const Panel& panel,
                                         std::span<const Mat4> transforms) {
    const auto samples=panelSamples(asset,car,panel,transforms);
    if (samples.empty()) return {};
    Bounds dimensions;
    for (const auto p:samples) dimensions.include(p);
    const auto fit=dimensions.box();
    const auto span=fit.halfExtent*2.f;
    if (span.x<.025f || span.y<.016f) return {};
    const auto rim=outline(samples,fit.center,fit.halfExtent);
    if (rim.size()<3u) return {};

    V3 floor=fit.center-V3{0,0,panel.recess};
    if (panel.structure==Structure::Bay) floor.z=dimensions.lower.z-panel.recess*1.35f;
    const auto inset=[&](V3 p,float scale,float depth) {
        return V3{rf::mix(fit.center.x,p.x,scale),rf::mix(fit.center.y,p.y,scale),p.z-depth};
    };
    std::vector<gfx::Vertex> vertices;
    vertices.reserve(512);
    for (std::size_t i=0;i<rim.size();++i) {
        const auto a=rim[i],b=rim[(i+1u)%rim.size()];
        const auto lowA=inset(a,.87f,panel.recess),lowB=inset(b,.87f,panel.recess);
        const auto lipA=inset(a,.995f,panel.recess*.17f),lipB=inset(b,.995f,panel.recess*.17f);
        triangle(vertices,panel,floor,lowA,lowB,liner);
        triangle(vertices,panel,lowA,lipA,lipB,steel);
        triangle(vertices,panel,lowA,lipB,lowB,steel);
    }

    switch (panel.structure) {
    case Structure::Bay: {
        const float depth=dimensions.lower.z-panel.recess*.64f;
        const bool powertrain=panel.detached==engineCover(car) || (car.stats && car.stats->position=="dual");
        // Twin stamped rails, strut mounts and the powertrain cover sit below the skin.
        for (const float side:{-1.f,1.f}) {
            hardware(vertices,panel,{floor.x+side*.31f*span.x,floor.y,depth-.025f},
                {.038f,.68f*span.y,.066f},steel);
            hardware(vertices,panel,{floor.x+side*.28f*span.x,floor.y+.22f*span.y,depth+.014f},
                {.115f,.115f,.040f},zinc,Shape::Round);
        }
        hardware(vertices,panel,{floor.x,floor.y,depth+.005f},{.48f*span.x,.60f*span.y,.084f},
            powertrain?coating:rubber);
        for (int rib=-2;rib<=2;++rib) {
            hardware(vertices,panel,{floor.x+float(rib)*span.x*.081f,floor.y,depth+.054f},
                {.021f,.43f*span.y,.016f},powertrain?steel:coating);
        }
        hardware(vertices,panel,{floor.x+.36f*span.x,floor.y-.15f*span.y,depth},
            {.077f,.092f,.049f},powertrain?copper:steel);
        if (powertrain) {
            hardware(vertices,panel,{floor.x-.34f*span.x,floor.y-.12f*span.y,depth+.015f},
                {.112f,.110f,.065f},steel,Shape::Round);
            hardware(vertices,panel,{floor.x+.17f*span.x,floor.y+.16f*span.y,depth+.055f},
                {.048f,.048f,.014f},copper,Shape::Round);
        }
        break;
    }
    case Structure::Fascia: {
        // Recessed crash beam with end mounts and an unpainted grille/radiator face.
        const float depth=dimensions.upper.z-panel.recess;
        const bool front=panel.detached==CrashPart::FrontBumper;
        hardware(vertices,panel,{floor.x,floor.y-.14f*span.y,depth},
            {.76f*span.x,.13f*span.y,.041f},steel);
        for (const float side:{-1.f,1.f}) {
            hardware(vertices,panel,{floor.x+side*.31f*span.x,floor.y,depth-.029f},
                {.075f*span.x,.42f*span.y,.064f},coating);
        }
        hardware(vertices,panel,{floor.x,floor.y+.09f*span.y,depth-.050f},
            {.45f*span.x,.35f*span.y,.032f},rubber);
        for (int fin=-2;fin<=2;++fin) {
            hardware(vertices,panel,{floor.x,floor.y+(.09f+.05f*float(fin))*span.y,depth-.029f},
                {.42f*span.x,.012f,.014f},front?steel:coating);
        }
        break;
    }
    case Structure::Sill:
        hardware(vertices,panel,floor,{.89f*span.x,.47f*span.y,.027f},coating);
        for (const float at:{-.31f,0.f,.31f}) {
            hardware(vertices,panel,{floor.x+at*span.x,floor.y,floor.z+.019f},
                {.048f,.53f*span.y,.022f},steel);
        }
        break;
    case Structure::Lamp:
        hardware(vertices,panel,floor,{.51f*span.x,.40f*span.y,.026f},coating);
        for (const float side:{-1.f,1.f}) {
            hardware(vertices,panel,{floor.x+side*.19f*span.x,floor.y,floor.z+.020f},
                {.047f*span.x,.36f*span.y,.022f},zinc);
        }
        break;
    }
    return vertices;
}

std::vector<gfx::Vertex> wheelWell(const CarSpec& car,unsigned corner) {
    const bool front=corner<2;
    const float side=corner%2?1.f:-1.f;
    const float radius=car.radius(front);
    const auto location=car.wheelMount(corner);
    const Panel panel{static_cast<CrashPart>(unsigned(CrashPart::LeftFrontWheel)+corner),{},
        Structure::Sill,{0,0,-side},y,{side,0,0},0.f};
    const V3 hub{car.axlePosition(front)*-side,radius-car.ride,
        std::abs(location.x)-car.tread(front)*.52f};
    std::vector<gfx::Vertex> mesh;
    // Close the inboard arch and leave room for the original brake and hub hardware.
    constexpr unsigned segments=12;
    const auto edge=[&](unsigned i) {
        const float angle=2.f*rf::pi*float(i%segments)/float(segments);
        return hub+V3{radius*.72f*std::cos(angle),radius*(.07f+.80f*std::sin(angle)),0};
    };
    for (unsigned i=0;i<segments;++i) {
        const auto a=edge(i),b=edge(i+1u);
        triangle(mesh,panel,hub,a,b,liner);
        if (i<segments/2) {
            const V3 opening{0,0,car.tread(front)*.25f};
            triangle(mesh,panel,a,b,b+opening,coating);
            triangle(mesh,panel,a,b+opening,a+opening,coating);
        }
    }
    hardware(mesh,panel,hub+V3{0,.50f*radius,.015f},{.070f,.57f*radius,.048f},steel);
    hardware(mesh,panel,hub+V3{0,.72f*radius,.012f},{.122f,.073f,.064f},coating);
    return mesh;
}

} // namespace

VehicleStructureView::VehicleStructureView(const gfx::Camera& camera,float aspect)
    : eye(camera.position),
      frustum(rf::cameraVisibilityMatrix(eye,rf::normalized(camera.direction),camera.fovDegrees,aspect,
          camera.nearPlane,camera.farPlane>0.f?camera.farPlane:3200.f,1.f)) {}

bool VehicleStructureView::sees(const Mat4& basis,const rf::VisibilityBounds& bounds,V3 openingNormal) const {
    const auto center=rf::transformPoint(basis,bounds.center);
    if (rf::dot(eye-center,rf::transformVector(basis,openingNormal))<=0.f) return false;
    const auto extent=absolute(rf::transformVector(basis,{bounds.halfExtent.x,0,0}))+
        absolute(rf::transformVector(basis,{0,bounds.halfExtent.y,0}))+
        absolute(rf::transformVector(basis,{0,0,bounds.halfExtent.z}));
    return frustum.intersects({center,extent});
}

VehicleInternals::VehicleInternals(gfx::Renderer& renderer,const CarSpec& car,const jsd::SceneAsset& asset)
    : renderer_(renderer) {
    const auto transforms=jsd::sampleAnimation(asset,-1,0.f);
    const bool authoredBay=std::ranges::any_of(asset.nodes,[](const auto& node) {
        return node.name=="LOD1/engine_bay" && !node.meshes.empty();
    });
    try {
        for (const auto& panel:panels) {
            if (authoredBay && panel.detached==engineCover(car)) continue;
            add(panel.detached,panel.out,fittedStructure(asset,car,panel,transforms));
        }
        for (unsigned i=0;i<4u;++i)
            add(static_cast<CrashPart>(unsigned(CrashPart::LeftFrontWheel)+i),{i%2?1.f:-1.f,0,0},wheelWell(car,i));
    } catch (...) {
        release();
        throw;
    }
}

void VehicleInternals::add(CrashPart panel,V3 normal,std::span<const gfx::Vertex> mesh) {
    if (mesh.empty()) return;
    auto& part=parts_[unsigned(panel)];
    Bounds bounds;
    for (const auto& vertex:mesh) bounds.include(vertex.p);
    part.bounds=bounds.box();
    part.openingNormal=normal;
    jsd::RigidUpload::run([&]{ part.mesh=renderer_.createMesh(mesh); });
}

void VehicleInternals::release() {
    for (const auto& part:parts_)
        if (part.mesh.value)
            jsd::RigidUpload::run([&]{ renderer_.destroyMesh(part.mesh); },jsd::RigidUpload::Kind::Release);
}

VehicleInternals::~VehicleInternals() { release(); }

void VehicleInternals::draw(const Mat4& chassis,const VehicleStructureView& view,uint32_t missing,
                            uint64_t id,gfx::SurfaceDamageId marks) const {
    gfx::Material material;
    material.alphaMode=gfx::AlphaMode::Opaque;
    material.roughness=.69f;
    material.metallic=.23f;
    material.doubleSided=true;
    material.castShadow=false;
    material.castLocalShadow=false;
    for (unsigned i=0;i<parts_.size();++i) {
        const auto& part=parts_[i];
        if (!part.mesh.value || !(missing&crashPart(CrashPart(i)))) continue;
        auto bounds=part.bounds;
        if (marks.value) bounds.halfExtent+=V3{.18f,.18f,.18f};
        if (!view.sees(chassis,bounds,part.openingNormal)) continue;
        gfx::Draw draw;
        draw.mesh=part.mesh;
        draw.material=material;
        draw.modelMatrix=chassis;
        draw.objectId=id+i;
        draw.captureInReflections=false;
        draw.captureInProbes=false;
        draw.surfaceDamage={marks,false};
        renderer_.submit(draw);
    }
}

} // namespace relay
