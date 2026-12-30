#include "vehicle_fitment.hpp"

#include <jsd/assets.hpp>
#include <algorithm>
#include <limits>

namespace relay {
namespace {
constexpr float missing=-std::numeric_limits<float>::infinity();
constexpr std::array mounts{
    std::pair{"hood_trim",CrashPart::Hood}, std::pair{"rear_deck",CrashPart::RearDeck},
    std::pair{"bumper_front",CrashPart::FrontBumper}, std::pair{"bumper_rear",CrashPart::RearBumper},
    std::pair{"skirt_neg",CrashPart::LeftSkirt}, std::pair{"skirt_pos",CrashPart::RightSkirt},
    std::pair{"mirror_neg",CrashPart::LeftMirror}, std::pair{"mirror_pos",CrashPart::RightMirror},
    std::pair{"wing",CrashPart::Wing}, std::pair{"windshield",CrashPart::Windshield},
    std::pair{"window_rear",CrashPart::RearWindow}, std::pair{"window_side_neg",CrashPart::LeftWindow},
    std::pair{"window_side_pos",CrashPart::RightWindow},
    std::pair{"wheel0",CrashPart::LeftFrontWheel}, std::pair{"wheel1",CrashPart::RightFrontWheel},
    std::pair{"wheel2",CrashPart::LeftRearWheel}, std::pair{"wheel3",CrashPart::RightRearWheel},
    std::pair{"headlamp_neg",CrashPart::LeftHeadlight}, std::pair{"headlamp_pos",CrashPart::RightHeadlight},
    std::pair{"taillamp_neg",CrashPart::LeftTaillight}, std::pair{"taillamp_pos",CrashPart::RightTaillight}
};

bool bodySkin(std::string_view material) {
    constexpr std::array shell{"Black","Carbon","Carbon body","Carbon roof","Carbon matte","Carbon weave",
        "Coated trim","Gloss trim","Graphite trim","Matte trim","Repair primer","Satin exterior","Satin hood",
        "Satin trim","Textured trim","Trim","Vinyl"};
    return material.starts_with("Paint") || std::ranges::find(shell,material)!=shell.end();
}

bool fasciaSkin(std::string_view material) {
    return bodySkin(material) || material=="Chrome" || material=="Polished chrome" ||
        material.find("rille")!=std::string_view::npos;
}

bool rimSkin(std::string_view material) {
    return material=="Wheel spokes" || material=="Wheel lips" || material=="Wheel barrels";
}

// A simplified tread can have flat spots even if its largest vertex
// radius is right. Bound the support for every spin angle once on import.
// The lower of two endpoint projections is conservative across each arc.
// A single bound per mesh avoids moving the hub up and down as it spins.
float minimumTreadSag(const jsd::MeshAsset& mesh,float radius) {
    constexpr unsigned count=128;
    static const auto directions=[] {
        std::array<V3,count+1> axes{};
        for (unsigned i=0;i<axes.size();++i) {
            const float a=2.f*rf::pi*float(i)/float(count);
            axes[i]={0,std::cos(a),std::sin(a)};
        }
        return axes;
    }();
    std::array<float,count> support{};
    for (const auto& vertex:mesh.vertices) {
        const auto p=vertex.p;
        if (p.y*p.y+p.z*p.z<radius*radius*.75f) continue;
        for (unsigned i=0;i<count;++i)
            support[i]=std::max(support[i],std::min(rf::dot(directions[i],p),rf::dot(directions[i+1],p)));
    }
    return std::clamp(radius-*std::ranges::min_element(support),0.f,.042f);
}

bool mirrorGroup(std::string_view group) { return group=="mirror_neg" || group=="mirror_pos"; }
}

void VehicleFitment::Bounds::add(V3 p) {
    if (!valid) { min=max=p; valid=true; return; }
    min={std::min(min.x,p.x),std::min(min.y,p.y),std::min(min.z,p.z)};
    max={std::max(max.x,p.x),std::max(max.y,p.y),std::max(max.z,p.z)};
}

VehicleFitment::Surface::Surface(float lowU,float highU,unsigned countU,float lowV,float highV,unsigned countV)
    :u0(lowU),v0(lowV),du((highU-lowU)/float(countU-1u)),dv((highV-lowV)/float(countV-1u)),
      columns(countU),rows(countV),depths(std::size_t(countU)*countV,missing) {}

void VehicleFitment::Surface::triangle(V3 a,V3 b,V3 c,float minimumDepth) {
    if (std::max({a.z,b.z,c.z})<minimumDepth) return;
    const auto ab=b-a,ac=c-a;
    const float area=ab.x*ac.y-ab.y*ac.x;
    if (std::abs(area)<1e-10f) return;
    const auto low=[](float a,float b,float c,float origin,float step) {
        return std::max(0,int(std::ceil((std::min({a,b,c})-origin)/step)));
    };
    const auto high=[](float a,float b,float c,float origin,float step,unsigned count) {
        return std::min(int(count)-1,int(std::floor((std::max({a,b,c})-origin)/step)));
    };
    const int firstU=low(a.x,b.x,c.x,u0,du),lastU=high(a.x,b.x,c.x,u0,du,columns);
    const int firstV=low(a.y,b.y,c.y,v0,dv),lastV=high(a.y,b.y,c.y,v0,dv,rows);
    const float invArea=1.f/area;
    constexpr float tolerance=-.0001f;
    for (int v=firstV;v<=lastV;++v) {
        const float y=v0+float(v)*dv-a.y;
        for (int u=firstU;u<=lastU;++u) {
            const float x=u0+float(u)*du-a.x;
            const float w1=(x*ac.y-y*ac.x)*invArea,w2=(ab.x*y-ab.y*x)*invArea;
            if (w1<tolerance || w2<tolerance || 1.f-w1-w2<tolerance) continue;
            const float depth=a.z+w1*ab.z+w2*ac.z;
            if (depth>=minimumDepth) {
                auto& sample=depths[std::size_t(v)*columns+unsigned(u)];
                sample=std::max(sample,depth);
            }
        }
    }
}

float VehicleFitment::Surface::sample(float u,float v,float fallback,bool contact) const {
    const float x=(u-u0)/du,y=(v-v0)/dv;
    if (!(x>=0.f && y>=0.f && x<=float(columns-1u) && y<=float(rows-1u))) return fallback;
    const unsigned i=std::min(unsigned(x),columns-2u),j=std::min(unsigned(y),rows-2u);
    const float a=x-float(i),b=y-float(j);
    const auto base=std::size_t(j)*columns+i;
    const std::array values{depths[base],depths[base+1u],depths[base+columns],depths[base+columns+1u]};
    if (std::ranges::all_of(values,[](float value) { return std::isfinite(value); })) {
        if (contact) {
            // A single wear patch reaches 48 mm either side of the skin.
            // Do not interpolate a virtual panel between separated layers.
            const auto [low,high]=std::ranges::minmax(values);
            if (high-low>.096f) return fallback;
        }
        return rf::mix(rf::mix(values[0],values[1],a),rf::mix(values[2],values[3],a),b);
    }
    if (contact) return fallback;

    // At a panel edge use only the immediately adjacent measured samples.
    // Blending a missing point across an opening would invent a mounting face.
    const std::array weights{(1.f-a)*(1.f-b),a*(1.f-b),(1.f-a)*b,a*b};
    float depth=0.f,coverage=0.f;
    for (unsigned k=0;k<values.size();++k) {
        if (!std::isfinite(values[k])) continue;
        depth+=values[k]*weights[k];
        coverage+=weights[k];
    }
    return coverage>=.30f?depth/coverage:fallback;
}

VehicleFitment::VehicleFitment(CarClass model,const jsd::SceneAsset& asset)
    :top_(-carSpec(model).width*.63f,carSpec(model).width*.63f,129u,
          -carSpec(model).length*.57f,carSpec(model).length*.57f,257u),
      sides_{Surface(top_.v0,-top_.v0,257u,-carSpec(model).ride-.08f,
                     carSpec(model).height-carSpec(model).ride+.13f,83u),
             Surface(top_.v0,-top_.v0,257u,-carSpec(model).ride-.08f,
                     carSpec(model).height-carSpec(model).ride+.13f,83u)},
      // Bumper lips and recesses need finer samples to keep scuffs on the outer face.
      ends_{Surface(top_.u0,-top_.u0,257u,sides_[0].v0,carSpec(model).height-carSpec(model).ride+.13f,165u),
            Surface(top_.u0,-top_.u0,257u,sides_[0].v0,carSpec(model).height-carSpec(model).ride+.13f,165u)},
      mirrors_{Surface(-carSpec(model).width*.68f,-carSpec(model).width*.28f,111u,0.f,carSpec(model).height*.64f,109u),
               Surface(carSpec(model).width*.28f,carSpec(model).width*.68f,111u,0.f,carSpec(model).height*.64f,109u)} {
    const auto& car=carSpec(model);
    const auto pose=jsd::sampleAnimation(asset,-1,0.f);
    const float sideLimit=car.width*.19f,endLimit=car.length*.10f;
    const auto height=[](V3 p) { return V3{p.x,p.z,p.y}; };
    const auto lateral=[](V3 p,float sign) { return V3{p.z,p.y,p.x*sign}; };
    const auto longitudinal=[](V3 p,float sign) { return V3{p.x,p.y,p.z*sign}; };
    const bool bakedMirrors=model==CarClass::HondaCivicFk8;
    constexpr float bakedY=.506f,bakedZ=.558f;
    std::vector<V3> points;
    for (std::size_t i=0;i<asset.nodes.size();++i) {
        const auto& node=asset.nodes[i];
        const std::string_view name=node.name;
        if (name.size()<5 || !name.starts_with("LOD") || name[4]!='/') continue;
        const auto level=unsigned(name[3]-'0');
        const auto group=name.substr(5);
        if (level>=vehicleMeshLods || (level && !group.starts_with("wheel"))) continue;
        const auto mount=std::ranges::find_if(mounts,[&](const auto& entry) { return entry.first==group; });
        const bool shell=group=="body" || group=="hood_trim" || group=="rear_deck" ||
            group=="bumper_front" || group=="bumper_rear" || group.starts_with("skirt_");
        const bool roofNode=group=="window_roof";
        const bool wheel=group.starts_with("wheel");
        if (!shell && !roofNode && group!="exhaust" && mount==mounts.end()) continue;
        const auto modelMatrix=wheel?Mat4::identity():pose[i];
        for (const int index:node.meshes) {
            const auto& mesh=asset.meshes[std::size_t(index)];
            const auto material=mesh.material>=0?std::string_view{asset.materials[std::size_t(mesh.material)].name}:std::string_view{};
            const bool tyre=material=="Tire" || material=="Tyre";
            if (wheel && tyre) {
                const auto corner=unsigned(group.back()-'0');
                wheels_[corner].minimumSag[level]=minimumTreadSag(mesh,car.radius(corner<2));
            }
            if (level || (wheel && !rimSkin(material) && !tyre)) continue;
            // Some targa roofs are exported as glass primitives inside the body node.
            const bool roof=roofNode || (group=="body" && material=="Window");
            const bool exterior=(shell && bodySkin(material)) || roof;
            const bool fascias=shell && fasciaSkin(material);
            const bool bakedMirror=bakedMirrors && group=="body" &&
                (exterior || material=="Mirror" || material=="Chrome" || material=="Grille");
            const bool frontGrille=(group=="body" || group=="bumper_front") &&
                material.find("rille")!=std::string_view::npos;
            const bool exhaust=group=="exhaust" || material=="Exhaust steel";
            if (!exterior && !fascias && !exhaust && !bakedMirror && mount==mounts.end()) continue;
            points.resize(mesh.vertices.size());
            for (std::size_t vertex=0;vertex<mesh.vertices.size();++vertex) {
                const auto point=rf::transformPoint(modelMatrix,mesh.vertices[vertex].p);
                points[vertex]=point;
                if (exterior || fascias) body_.add(point);
                if (mount!=mounts.end() && !tyre) mounts_[unsigned(mount->second)].add(point);
                if (wheel) {
                    auto& seat=wheels_[unsigned(group.back()-'0')];
                    const float radius=std::hypot(point.y,point.z);
                    if (tyre) {
                        seat.tyre.add(point);
                        seat.treadRadius=std::max(seat.treadRadius,radius);
                    } else seat.lipRadius=std::max(seat.lipRadius,radius);
                }
                if (frontGrille && point.z>car.length*.40f && point.y<car.height*.37f-car.ride)
                    grille_.add(point);
                if (exhaust && point.z<-car.length*.38f) {
                    const auto bank=std::abs(point.x)<car.width*.16f?1u:point.x<0.f?0u:2u;
                    exhausts_[bank].add(point);
                }
                // This legacy GLB bakes its mirrors into the body node.
                if (bakedMirror && std::abs(point.x)>car.width*.48f && std::abs(point.y-bakedY)<.065f &&
                    std::abs(point.z-bakedZ)<.093f) {
                    const auto mirror=point.x<0.f?CrashPart::LeftMirror:CrashPart::RightMirror;
                    mounts_[unsigned(mirror)].add(point);
                }
            }
            if (!exterior && !fascias && !bakedMirror && !mirrorGroup(group)) continue;
            const auto at=[&](std::size_t vertex) { return points[mesh.indices.empty()?vertex:mesh.indices[vertex]]; };
            const auto count=mesh.indices.empty()?points.size():mesh.indices.size();
            for (std::size_t vertex=0;vertex+2u<count;vertex+=3u) {
                const auto a=at(vertex),b=at(vertex+1u),c=at(vertex+2u);
                if (exterior) {
                    top_.triangle(height(a),height(b),height(c),missing);
                    if (!roof) for (unsigned direction=0;direction<2u;++direction) {
                        const float sign=direction?1.f:-1.f;
                        sides_[direction].triangle(lateral(a,sign),lateral(b,sign),lateral(c,sign),sideLimit);
                    }
                }
                if (fascias) for (unsigned direction=0;direction<2u;++direction) {
                    const float sign=direction?1.f:-1.f;
                    ends_[direction].triangle(longitudinal(a,sign),longitudinal(b,sign),longitudinal(c,sign),endLimit);
                }
                if (mirrorGroup(group)) mirrors_[unsigned(group=="mirror_pos")].triangle(a,b,c,missing);
                if (bakedMirror && std::min({a.y,b.y,c.y})<bakedY+.065f &&
                    std::max({a.y,b.y,c.y})>bakedY-.065f &&
                    std::min({a.z,b.z,c.z})<bakedZ+.09f &&
                    std::max({a.z,b.z,c.z})>bakedZ-.09f) {
                    for (unsigned direction=0;direction<2u;++direction) {
                        const float sign=direction?1.f:-1.f;
                        if (std::max({a.x*sign,b.x*sign,c.x*sign})>car.width*.48f)
                            mirrors_[direction].triangle(a,b,c,bakedZ-.09f);
                    }
                }
            }
        }
    }
    if (!body_.valid) {
        body_.add({-car.width*.5f,-car.ride,-car.length*.5f});
        body_.add({car.width*.5f,car.height-car.ride,car.length*.5f});
    }
}

float VehicleFitment::contactGap(ContactFace face,float sign,V3 point) const {
    constexpr float invalid=std::numeric_limits<float>::quiet_NaN();
    const auto index=unsigned(sign>0.f);
    if (face==ContactFace::End)
        return ends_[index].sample(point.x,point.y,invalid,true)*sign-point.z;
    if (face==ContactFace::Side)
        return sides_[index].sample(point.z,point.y,invalid,true)*sign-point.x;
    return top_.sample(point.x,point.z,invalid,true)-point.y;
}

float VehicleFitment::top(float x,float z,float fallback) const {
    return top_.sample(x,z,fallback);
}
float VehicleFitment::side(float sign,float y,float z,float fallback) const {
    return sides_[unsigned(sign>0.f)].sample(z,y,fallback*sign)*sign;
}
float VehicleFitment::end(float sign,float x,float y,float fallback) const {
    return ends_[unsigned(sign>0.f)].sample(x,y,fallback*sign)*sign;
}
float VehicleFitment::mirror(float sign,float x,float y,float fallback) const {
    return mirrors_[unsigned(sign>0.f)].sample(x,y,fallback);
}

} // namespace relay
