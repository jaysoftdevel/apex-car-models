#pragma once

#include "fitted_cockpit.hpp"
#include "geometry.hpp"
#include "paint_finishes.hpp"
#include "vehicle_art.hpp"

namespace relay {

// Shared by all closed-shell imports. Geometry is uploaded with DriverArt, so
// pressing V never reads a file, rebuilds a GLB or creates a new mesh.
class CockpitArt {
    enum Part : unsigned { Trim, Bonnet, Binnacle, Graduations, Needle, Wheel, Count };
    gfx::Renderer& renderer_;
    std::array<gfx::MeshId,Count> meshes_{};

    static Mat4 rotateZ(float angle) {
        return rf::compose({},{0,0,std::sin(.5f*angle),std::cos(.5f*angle)});
    }
    static constexpr Color leather{.074f,.082f,.094f,1},black{.016f,.020f,.026f,1},alloy{.42f,.48f,.52f,1};
    static constexpr float dialX=.076f,dialY=-.245f,dialZ=.695f;
    static constexpr float sweep(float value) { return rf::pi*(1.5f*value-.75f); }
    static V3 dial(float sign) { return {sign*dialX,dialY,dialZ}; }

    // Curved lip and grips have smooth normals all the way round the rim.
    static void ring(MeshBuilder& out,V3 at,float radius,float tube,Color color,bool grip=false) {
        constexpr int slices=80,sides=12;
        const auto vertex=[&](int i,int j,Color c) {
            const float a=2.f*rf::pi*float(i%slices)/slices,b=2.f*rf::pi*float(j%sides)/sides;
            const V3 radial{std::sin(a),std::cos(a),0};
            const auto normal=radial*std::cos(b)+V3{0,0,std::sin(b)};
            return gfx::Vertex{at+radial*radius+normal*tube,normal,c,0,0};
        };
        for (int i=0;i<slices;++i) {
            const auto c=grip && (i==0 || i==slices-1)?Color{.95f,.47f,.045f,1}:color;
            for (int j=0;j<sides;++j)
                out.smoothQuad(vertex(i,j,c),vertex(i+1,j,c),vertex(i+1,j+1,c),vertex(i,j+1,c));
        }
    }

    static void windshield(MeshBuilder& out,const Mesh& box) {
        using namespace scene_detail;
        // Tapered A-pillars, rubber seals and low side bolsters. The opening
        // tracks the exact four points used by the rain and wiper projection.
        for (const float side:{-1.f,1.f}) {
            const V3 top{side*upper.x,upper.y,upper.z},base{side*lower.x,lower.y,lower.z};
            const auto strip=[&](float x,float width,Color color) {
                const V3 offset{side*x,0,0};
                out.quad(base+offset,top+offset,top+offset+V3{side*width,0,0},
                    base+offset+V3{side*width,0,0},color,{0,0,-1});
            };
            strip(0,.026f,black);
            strip(.026f,.075f,leather);
            // The folded inner face catches light from the side window.
            out.quad(base+V3{side*.03f,0,-.002f},top+V3{side*.03f,0,-.002f},
                top+V3{side*.067f,.005f,-.044f},base+V3{side*.067f,.005f,-.044f},leather,{-side,0,0});
            out.quad(base+V3{side*.067f,.005f,-.044f},top+V3{side*.067f,.005f,-.044f},
                top+V3{side*.101f,0,0},base+V3{side*.101f,0,0},black,{side,0,0});
            strip(.101f,.017f,black);
            out.box(box,{side*1.082f,-.46f,.46f},{.16f,.372f,1.04f},leather);
            out.box(box,{side*1.004f,-.293f,.48f},{.026f,.032f,1.02f},black);
            out.box(box,{side*.97f,-.37f,.54f},{.026f,.009f,1.f},alloy);
        }
        out.box(box,{0,upper.y+.047f,upper.z},{1.91f,.1f,.075f},black);
        // Rolled dashboard over a continuous fascia with a brushed-metal reveal.
        constexpr std::array<V3,6> edge{{{0,-.282f,.99f},{0,-.254f,.77f},{0,-.260f,.68f},
                                         {0,-.28f,.66f},{0,-.34f,.64f},{0,-.81f,.58f}}};
        const V3 span{1.035f,0,0};
        for (size_t i=1;i<edge.size();++i)
            out.quad(edge[i-1]-span,edge[i-1]+span,edge[i]+span,edge[i]-span,i<4?leather:black,{0,1,-1});
        out.box(box,{0,-.316f,.646f},{2.04f,.008f,.021f},alloy);
        out.box(box,{0,-.294f,.649f},{2.03f,.025f,.022f},black);
        for (int i=0;i<3;++i)
            out.box(box,{0,-.286f-.008f*i,.636f},{2.01f,.002f,.003f},leather);
        for (const float side:{-1.f,1.f}) {
            out.box(box,{side*.18f,-.295f,.627f},{.012f,.028f,.018f},alloy);
            out.box(box,{side*.19f,-.25f,.822f},{.29f,.007f,.05f},black);
        }
    }

    static void bonnet(MeshBuilder& out) {
        // Unit width and length, scaled to the front overhang of this car.
        constexpr std::array<float,6> rib{0,.50f,.62f,.70f,.89f,1.f};
        constexpr std::array<float,6> lift{0,.005f,.016f,.040f,.038f,-.018f};
        const auto point=[&](float side,size_t i,float z) {
            return V3{side*rib[i]*(1.f-.085f*z),lift[i]-.16f*z-.035f*z*z,z};
        };
        for (const float side:{-1.f,1.f}) for (size_t i=1;i<rib.size();++i)
            for (int j=0;j<6;++j) {
                const float a=j/6.f,b=(j+1)/6.f;
                out.quad(point(side,i-1,a),point(side,i,a),point(side,i,b),point(side,i-1,b),{},{0,1,0});
            }
    }

    static void instruments(MeshBuilder& pod,MeshBuilder& ticks,const Mesh& box,const Mesh& sphere) {
        pod.box(box,{0,-.36f,.70f},{.352f,.238f,.139f},black);
        for (const float side:{-1.f,1.f}) {
            const auto at=dial(side);
            pod.add(sphere,rf::compose(at+V3{0,.001f,.011f},{},{.193f,.172f,.215f}),leather);
            // Recessed face in front of its cowl.
            const auto face=at-V3{0,0,.098f};
            pod.add(sphere,rf::compose(face,{},{.149f,.148f,.016f}),black);
            ring(pod,face,.071f,.004f,alloy);
            for (int tick=0;tick<=40;++tick) {
                const bool major=tick%5==0;
                const auto basis=rf::compose(face)*rotateZ(sweep(tick/40.f));
                ticks.add(box,basis*rf::compose({0,major?.055f:.059f,-.009f},{},
                    {major?.0028f:.0013f,major?.012f:.005f,.001f}));
            }
            pod.add(sphere,rf::compose(face+V3{0,0,-.015f},{},{.024f,.024f,.013f}),alloy);
        }
    }

    static void wheel(MeshBuilder& out,const Mesh& box,const Mesh& sphere) {
        ring(out,{},scene_detail::gripRadius,.0185f,leather,true);
        for (const float side:{-1.f,1.f}) {
            const auto basis=rotateZ(side*1.40f);
            out.add(box,basis*rf::compose({0,-.109f,0},{},{.048f,.098f,.024f}),black);
            out.add(box,basis*rf::compose({.019f*side,-.11f,-.013f},{},{.006f,.079f,.006f}),alloy);
            for (int i=0;i<3;++i)
                out.add(box,basis*rf::compose({0,-.092f-.017f*i,-.013f},{},{.017f,.012f,.005f}),leather);
            out.beam(box,{side*.042f,-.04f,0},{side*.017f,-.156f,0},.016f,.019f,alloy);
        }
        out.add(sphere,rf::compose({},{},{.164f,.131f,.065f}),leather);
        ring(out,{0,0,-.029f},.036f,.0016f,alloy);
        for (int i=0;i<60;++i) {
            const auto seam=rotateZ(rf::pi*(i-30)/60.f);
            out.add(box,seam*rf::compose({0,.155f,-.014f},{},{.004f,.0012f,.0012f}),alloy);
        }
        out.beam(box,{-.018f,-.011f,-.033f},{0,.015f,-.033f},.005f,.003f,alloy);
        out.beam(box,{.018f,-.011f,-.033f},{0,.015f,-.033f},.005f,.003f,alloy);
    }

public:
    explicit CockpitArt(gfx::Renderer& renderer):renderer_(renderer) {
        const auto box=gfx::makeBox(),sphere=gfx::makeSphere(28,16);
        std::array<MeshBuilder,Count> geometry;
        windshield(geometry[Trim],box);
        bonnet(geometry[Bonnet]);
        instruments(geometry[Binnacle],geometry[Graduations],box,sphere);
        geometry[Needle].box(box,{0,.029f,0},{.0038f,.056f,.002f});
        wheel(geometry[Wheel],box,sphere);
        for (unsigned i=0;i<Count;++i) {
            const auto indexed=gfx::indexTriangleSoup(geometry[i].vertices);
            meshes_[i]=renderer_.createIndexedMesh(indexed.vertices,indexed.indices);
        }
    }
    ~CockpitArt() { for (auto mesh:meshes_) renderer_.destroyMesh(mesh); }
    CockpitArt(const CockpitArt&)=delete;
    CockpitArt& operator=(const CockpitArt&)=delete;

    void draw(CarClass model,const Mat4& pose,const DriverFit& fit,const VehicleLook& look,uint64_t id) const {
        const auto& spec=carSpec(model);
        const auto eye=fit.eyes;
        const auto atEye=pose*rf::compose(eye);
        gfx::Material trim;
        trim.surfaceWorld=trim.castShadow=trim.castLocalShadow=false;
        trim.roughness=.65f;
        trim.doubleSided=true;
        trim.detail={144.f,.012f,.033f,.051f};
        trim.emissive={.0021f,.0028f,.0036f,1};
        const auto submit=[&](Part part,const Mat4& basis,const gfx::Material& material,unsigned slot=0) {
            gfx::Draw call;
            call.mesh=meshes_[part];
            call.material=material;
            call.modelMatrix=basis;
            call.captureInProbes=call.captureInReflections=false;
            // Each driver uses four 32-ID seat blocks. Reserve 128+ for this view.
            call.objectId=(id|(1ull<<39))+128u+unsigned(part)+slot;
            renderer_.submit(call);
        };
        const float span=spec.width*scene_detail::paneHalfWidth;
        submit(Trim,atEye*rf::compose({-eye.x,0,0},{},{span,1,1}),trim);
        if (!look.damage || !look.damage->missing(CrashPart::Hood)) {
            auto paint=trim;
            paint.albedo=paintColor(look.style.paint,look.paint);
            const auto response=paintResponse(look.style.paint,{.22f,.29f,.86f,.18f});
            paint.metallic=response.metallic;
            paint.roughness=response.roughness;
            paint.clearcoat=response.coat;
            paint.clearcoatRoughness=response.coatRoughness;
            paint.wetness=look.wetness;
            paint.detail={};
            const float start=scene_detail::lower.z-.02f;
            const float length=std::max(.18f,.48f*spec.length-spec.massCenter()-eye.z-start);
            submit(Bonnet,atEye*rf::compose({-eye.x,-.336f,start},{},{span,length,length}),paint);
        }
        submit(Binnacle,atEye,trim);
        auto lit=trim;
        lit.emissive={.58f,.87f,.95f,1};
        submit(Graduations,atEye,lit);
        lit.emissive={1.6f,.086f,.028f,1};
        const auto pointer=[&](float side,float fraction,unsigned slot) {
            const auto center=dial(side)-V3{0,0,.110f};
            submit(Needle,atEye*rf::compose(center)*rotateZ(sweep(rf::clamp(fraction))),lit,slot);
        };
        pointer(1.f,std::abs(look.speed)/(320.f/3.6f),0);
        pointer(-1.f,look.rpm/std::max(1.f,spec.redline),Count);
        const auto steering=rotateZ(VehicleArt::steeringWheelAngle(look.steering));
        submit(Wheel,pose*fit.rim->chassis*steering,trim);
    }
};
} // namespace relay
