#include "vehicle_lamps.hpp"
#include <frontier/punctual.hpp>
#include <jsd/detail/json.hpp>
#include <cctype>

#include <algorithm>
#include <array>
#include <stdexcept>
#include <string_view>

namespace relay {

VehicleLightRig::VehicleLightRig(const jsd::SceneAsset& asset) {
    for (auto& row:rear_) for (auto& bank:row) bank.intensity=0.f;
    if (asset.lights.empty()) return;
    const auto pose=jsd::sampleAnimation(asset,-1,0.f,false);
    sources_.reserve(asset.lights.size());
    std::array<int,2> rank{};
    for (const auto& entry:asset.lights) {
        Source src;
        // Vehicle controls are optional. A bare KHR light is always powered
        // unless its name identifies a switched circuit.
        using Json=nlohmann::json;
        const auto extras=Json::parse(entry.extras,nullptr,false);
        const Json empty=Json::object();
        const auto& meta=extras.is_object() && extras.contains("vehicleLight") &&
            extras.at("vehicleLight").is_object()?extras.at("vehicleLight"):empty;
        const auto text=[&](const char* key) {
            return meta.contains(key) && meta.at(key).is_string()?meta.at(key).get<std::string>():std::string{};
        };
        src.light=rf::gfx::transformPunctual(entry.light,pose.at(entry.node));
        if (rf::length(src.light.sourceSpan)>0.f)
            src.light.sourceRadiusMetres=std::clamp(std::min(rf::length(src.light.sourceSpan),
                rf::length(src.light.sourceCrossSpan)),.001f,.12f);
        auto role=text("role");
        auto control=text("control");
        if (role.empty() && control.empty()) role=asset.nodes.at(entry.node).name+" "+entry.name;
        std::string label=control+" "+role;
        for (char& ch:label) ch=char(std::tolower(static_cast<unsigned char>(ch)));
        auto has=[&](std::string_view word) { return label.find(word)!=std::string::npos; };
        // Bank indices follow the geometry, not an exporter's left/right convention.
        const auto origin=rf::transformPoint(pose.at(entry.node),{});
        src.bank=unsigned(origin.x>0.f);
        src.signalMask=1u<<src.bank;
        if (has("indicator")||has("signal")||has("turn_")||has("blinker")) {
            src.control=Control::Indicator;
            const bool front=text("end").empty()?(has("front")||(!has("rear")&&origin.z>0)):text("end")=="front";
            src.lens=front?VehicleLampKind::FrontSignal:VehicleLampKind::RearSignal;
            if (has("turn_left")||text("side")=="left") src.signalMask=2u;
            else if (has("turn_right")||text("side")=="right") src.signalMask=1u;
        } else if (has("reverse")||has("backup")) {
            src.control=Control::Reverse;
            src.lens=VehicleLampKind::Reverse;
        } else if (has("brake")||has("stoplight")||has("stop_lamp")||has("stop light")) {
            src.control=Control::Brake;
            src.lens=VehicleLampKind::Tail;
            separateBrake_=true;
        } else if (has("tail")) {
            src.control=Control::Tail;
            src.lens=VehicleLampKind::Tail;
        } else if (has(" head")||has("headlight")||has("headlamp")||has("projector")||has("drl")||has("daytime")||has("low_beam")||has("high_beam")) {
            src.control=Control::Running;
            src.lens=VehicleLampKind::Head;
        }
        auto element=text("element");
        if (element.empty() && (has("drl") || has("daytime"))) element="drl";
        if (src.control==Control::Brake) {
            src.element=element=="stopBar"?LensCircuit::HighStop:LensCircuit::Brake;
            segmentedBrake_|=element=="stop" || element=="stopBar";
        } else if (src.control==Control::Tail) src.element=LensCircuit::Tail;
        else if (src.control==Control::Running) {
            src.element=element=="drl"?LensCircuit::Guide:LensCircuit::Projector;
            segmentedHead_|=element=="drl";
        }
        if (src.element==LensCircuit::Guide || src.element==LensCircuit::Brake ||
            src.element==LensCircuit::Tail || src.element==LensCircuit::HighStop)
            src.light.fogScattering=.10f;
        src.onIntensity=src.light.intensity;
        if (src.control!=Control::Always && src.onIntensity==0.f &&
            meta.contains("onIntensityCd") && meta.at("onIntensityCd").is_number()) {
            const auto peak=meta.at("onIntensityCd").get<float>();
            if (std::isfinite(peak) && peak>0.f) src.onIntensity=peak;
        }
        // A DCC export can use several nested cones (spot, spread, apron)
        // for the same reflector. Select by role before flux, independently
        // on each side, so node order and mirrored exports do not matter.
        if (src.element==LensCircuit::Projector && src.onIntensity>0.f &&
            src.light.type!=rf::gfx::LightType::Directional) {
            // Some exporters carry the role in extras and the optic in the node name.
            label+=" "+element+" "+asset.nodes.at(entry.node).name+" "+entry.name;
            for (char& ch:label) ch=char(std::tolower(static_cast<unsigned char>(ch)));
            const bool primary=has("projector") || has("low_beam") || has("low beam");
            const bool fill=has("apron") || has("spread") || has("high_beam") || has("high beam");
            const int score=fill?1:primary?4:src.light.type==rf::gfx::LightType::Spot?3:2;
            auto& chosen=projector_[src.bank];
            if (score>rank[src.bank] || (score==rank[src.bank] && src.onIntensity>sources_[chosen].onIntensity)) {
                rank[src.bank]=score;
                chosen=sources_.size();
            }
        }
        sources_.push_back(src);
    }
    // Older files may name the stop lenses separately without tagging their
    // KHR brake as a row of cells. Preserve the running rim on those cars.
    if (separateBrake_ && !segmentedBrake_) {
        for (const auto& node:asset.nodes) {
            if (!node.name.starts_with("LOD0/taillamp_")) continue;
            for (const int index:node.meshes) {
                const auto material=asset.meshes.at(index).material;
                if (material>=0 && asset.materials.at(material).name=="Stop lens") discreteStops_=true;
            }
        }
    }
    prepareRearBanks();
}

// Cache the four switch combinations once per model. Never move a centre
// brake strip into one of the outboard banks or spend one light per diode
// at motorway distances. A single emitter retains its authored aperture.
void VehicleLightRig::prepareRearBanks() {
    using namespace rf;
    for (unsigned mode=1;mode<rear_.size();++mode) {
        const VehicleLampState state{bool(mode&1u),bool(mode&2u)};
        for (unsigned side=0;side<rear_[mode].size();++side) {
            auto& out=rear_[mode][side];
            V3 energy{},centre{},axis{};
            float total=0.f,peak=0.f;
            V3 lo{},hi{};
            unsigned count=0;
            for (const auto& s:sources_) {
                if (s.lens!=VehicleLampKind::Tail || s.light.type==gfx::LightType::Directional) continue;
                if ((s.element==LensCircuit::HighStop?2u:s.bank)!=side) continue;
                const auto& l=s.light;
                const float cd=intensity(s,state);
                const V3 rgb{l.color.r,l.color.g,l.color.b};
                if (cd<=0.f || dot(rgb,rgb)==0.f) continue;
                if (cd>peak) { out=l; peak=cd; }
                total+=cd;
                energy+=rgb*cd;
                centre+=l.position*cd;
                if (l.type==gfx::LightType::Spot) axis+=l.direction*cd;
                if (count++==0) lo=hi=l.position;
                const float dx=std::abs(l.sourceSpan.x)+std::abs(l.sourceCrossSpan.x);
                const float dy=std::abs(l.sourceSpan.y)+std::abs(l.sourceCrossSpan.y);
                lo.x=std::min(lo.x,l.position.x-dx);
                lo.y=std::min(lo.y,l.position.y-dy);
                hi.x=std::max(hi.x,l.position.x+dx);
                hi.y=std::max(hi.y,l.position.y+dy);
            }
            if (!count) continue;
            out.intensity=total;
            if (count==1) continue;
            out.position=centre/total;
            if (length(axis)>.0001f) out.direction=normalized(axis);
            out.color={clamp(energy.x/total),clamp(energy.y/total),clamp(energy.z/total),1.f};
            out.sourceSpan={.5f*(hi.x-lo.x),0,0};
            out.sourceCrossSpan={0,.5f*(hi.y-lo.y),0};
        }
    }
}

float VehicleLightRig::intensity(const Source& src,VehicleLampState state) const {
    switch (src.control) {
    case Control::Running: return state.running?src.onIntensity:0.f;
    case Control::Tail: return state.running || (state.brake && !separateBrake_)?src.onIntensity:0.f;
    case Control::Brake: return state.brake?src.onIntensity:0.f;
    case Control::Indicator: return (state.indicators&src.signalMask)?src.onIntensity:0.f;
    case Control::Reverse: return state.reverse?src.onIntensity:0.f;
    default: return src.light.intensity;
    }
}

rf::gfx::Light VehicleLightRig::sample(size_t index,const rf::Mat4& chassis,VehicleLampState state) const {
    const auto& src=sources_.at(index);
    auto l=src.light;
    l.intensity=intensity(src,state);
    return l.intensity>0.f?rf::gfx::transformPunctual(l,chassis):l;
}

rf::gfx::Light VehicleLightRig::rendered(size_t index,const rf::Mat4& chassis,VehicleLampState state,
                                        bool traffic,float rearFade,float frontFade,float rearReach) const {
    const auto& src=sources_.at(index);
    const bool head=src.lens==VehicleLampKind::Head;
    const bool tail=src.lens==VehicleLampKind::Tail;
    const bool projector=head && src.element==LensCircuit::Projector &&
        src.light.type!=rf::gfx::LightType::Directional;
    if ((projector && index!=projector_[src.bank]) || (tail && rearFade<=0.f) || (head && frontFade<=0.f)) {
        auto dark=src.light;
        dark.intensity=0.f;
        return dark;
    }
    auto light=sample(index,chassis,state);
    if (light.intensity<=0.f) return light;
    if (head) {
        light.intensity*=rf::clamp(frontFade);
        if (projector) rf::gfx::applyVehicleLowBeam(light,traffic,chassis);
        else if (src.element==LensCircuit::Guide) {
            // DRLs light the optical pocket. The mesh remains visible at
            // distance, but each LED must not paint its own spot on the road.
            const float pocket=std::max({.15f,rf::length(light.sourceSpan),rf::length(light.sourceCrossSpan)});
            light.radius=light.radius>0.f?std::min(pocket,light.radius):pocket;
            light.fogScattering=0.f;
        }
    } else if (tail) {
        light.intensity*=rf::clamp(rearFade);
        if (light.radius>0.f) light.radius=std::max(light.radius,rearReach);
    }
    return light;
}

rf::Color VehicleLightRig::lens(VehicleLampKind kind,unsigned bank,VehicleLampState state,LensCircuit circuit) const {
    rf::Color result{0,0,0,1};
    for (const auto& src:sources_) {
        if (src.lens!=kind || (circuit!=LensCircuit::HighStop && bank!=src.bank)) continue;
        if (circuit==LensCircuit::Brake || circuit==LensCircuit::HighStop) {
            if (src.control!=Control::Brake || (segmentedBrake_ && src.element!=circuit)) continue;
        } else if (circuit==LensCircuit::Tail && separateStopCells() && src.element!=circuit) continue;
        else if (kind==VehicleLampKind::Head && segmentedHead_ &&
                 circuit!=LensCircuit::Combined && circuit!=src.element) continue;
        if (intensity(src,state)<=0.f) continue;
        result.r=std::max(result.r,src.light.color.r);
        result.g=std::max(result.g,src.light.color.g);
        result.b=std::max(result.b,src.light.color.b);
    }
    return result;
}


namespace {
using rf::V3;

// Intersect the actual luminous triangles with a transverse plane. Merge
// adjacent fragments of the same guide only. A loop has two intervals over
// most of its width, with unlit reflector material between them.
BrakeLens sampleLens(const std::vector<V3>& triangles,bool front=false) {
    BrakeLens lens{};
    if (triangles.empty()) return lens;
    const auto extent=[&](auto axis) {
        const auto bounds=std::ranges::minmax(triangles,{},axis);
        return std::pair{axis(bounds.min),axis(bounds.max)};
    };
    const auto [x0,x1]=extent([](V3 p){return p.x;});
    const auto [y0,y1]=extent([](V3 p){return p.y;});
    const bool horizontal=x1-x0>=y1-y0;
    const auto along=[&](V3 p){return horizontal?p.x:p.y;};
    const auto across=[&](V3 p){return horizontal?p.y:p.x;};
    const float width=std::max(x1-x0,y1-y0);
    if (width<.001f) return lens;
    const V3 axis=horizontal?V3{1,0,0}:V3{0,1,0};
    const float sign=front?1.f:-1.f;
    struct Interval {float low,high,depth;};
    std::vector<Interval> intervals;
    std::vector<BrakeLens::Section> samples;
    const auto slice=[&](unsigned slices) {
        samples.clear();
        const float pitch=width/float(slices);
        for (unsigned s=0;s<slices;++s) {
            const float u=(horizontal?x0:y0)+(float(s)+.5f)*pitch;
            intervals.clear();
            for (std::size_t t=0;t+2<triangles.size();t+=3) {
                Interval hit{1.e6f,-1.e6f,-1.e6f};
                for (unsigned edge=0;edge<3;++edge) {
                    const V3 a=triangles[t+edge],b=triangles[t+(edge+1)%3];
                    const float ua=along(a),ub=along(b);
                    if ((ua<u)==(ub<u)) continue;
                    const auto p=rf::mix(a,b,(u-ua)/(ub-ua));
                    hit.low=std::min(hit.low,across(p));
                    hit.high=std::max(hit.high,across(p));
                    hit.depth=std::max(hit.depth,p.z*sign);
                }
                if (hit.high>hit.low) intervals.push_back(hit);
            }
            std::ranges::sort(intervals,{},&Interval::low);
            for (std::size_t i=0;i<intervals.size();) {
                auto band=intervals[i++];
                while (i<intervals.size() && intervals[i].low<=band.high+.00035f) {
                    band.depth=std::max(band.depth,intervals[i].depth);
                    band.high=std::max(band.high,intervals[i++].high);
                }
                const float v=(band.low+band.high)*.5f,z=sign*band.depth;
                samples.push_back({horizontal?V3{u,v,z}:V3{v,u,z},band.high-band.low});
            }
        }
        return pitch;
    };
    lens.pitch=slice(std::clamp(unsigned(std::ceil(width/.020f)),4u,32u));
    if (samples.empty()) return lens;
    lens.count=unsigned(std::min(samples.size(),lens.sections.size()));
    for (unsigned i=0;i<lens.count;++i) {
        auto& section=lens.sections[i];
        section=samples[(2*i+1)*samples.size()/(2*lens.count)];
        lens.centre+=section.point*(1.f/float(lens.count));
    }
    lens.span=axis*(width*.5f);
    lens.crossSpan=rf::cross(axis,V3{0,0,sign})*(.5f*std::min(x1-x0,y1-y0));
    // Coarsen only occupied intervals. A second, coarse scan can miss
    // slim horizontal strips in a tall housing. Fit contiguous rows from
    // the fine intersections instead, without crossing gaps or dark holes.
    struct Run { V3 first,last; float sum; unsigned count; };
    std::vector<Run> runs;
    const auto pitch=lens.pitch;
    for (unsigned i=0;i<lens.count;++i) {
        const auto& section=lens.sections[i];
        Run* best=nullptr;
        float cost=2.f*pitch;
        for (auto& row:runs) {
            const auto delta=section.point-row.last;
            if (std::abs(along(delta)-pitch)>.01f*pitch || float(row.count)*pitch>=.085f) continue;
            const float distance=rf::length(delta);
            if (distance<cost) {
                best=&row;
                cost=distance;
            }
        }
        if (best) {
            best->last=section.point;
            best->sum+=section.thickness;
            ++best->count;
        } else runs.push_back({section.point,section.point,section.thickness,1u});
    }
    lens.patchCount=unsigned(std::min(runs.size(),lens.patches.size()));
    float total=0.f;
    for (unsigned i=0;i<lens.patchCount;++i) {
        const auto& row=runs[(2*i+1)*runs.size()/(2*lens.patchCount)];
        const V3 tangent=row.count>1?(row.last-row.first)/float(row.count-1u):axis*pitch;
        const V3 span=tangent*(.5f*float(row.count));
        const V3 cross=rf::normalized(rf::cross(span,V3{0,0,sign}))*
            (.5f*std::max(.002f,row.sum/float(row.count)));
        const float area=rf::length(span)*rf::length(cross);
        lens.patches[i]={(row.first+row.last)*.5f,span,cross,area};
        total+=area;
    }
    for (unsigned i=0;i<lens.patchCount;++i) lens.patches[i].weight/=total;
    return lens;
}
} // namespace

BrakeLenses readBrakeLenses(const jsd::SceneAsset& asset,float massCenter,const VehicleLightRig& rig) {
    BrakeLenses result{};
    // Match the material circuit. On segmented rigs the outer running
    // guide stays dim while only the inset stop cells flare under braking.
    const bool separate=rig.separateStopCells();
    if (rig.authored()) {
        std::array<rf::Color,3> tint;
        for (unsigned bank=0;bank<tint.size();++bank) {
            const auto circuit=bank==2u?LensCircuit::HighStop:separate?LensCircuit::Brake:LensCircuit::Tail;
            tint[bank]=rig.lens(VehicleLampKind::Tail,bank,{false,true},circuit);
        }
        for (auto& level:result) level.brakeTint=tint;
    }
    const auto transforms=jsd::sampleAnimation(asset,-1,0.f);
    std::array<std::array<std::vector<V3>,5>,vehicleMeshLods> triangles;
    for (std::size_t i=0;i<asset.nodes.size();++i) {
        const auto& node=asset.nodes[i];
        const std::string_view name=node.name;
        if (!name.starts_with("LOD") || name.size()<6 || name[3]<'0' ||
            name[3]>=char('0'+vehicleMeshLods) || name[4]!='/') continue;
        const unsigned level=unsigned(name[3]-'0');
        const auto panel=name.substr(5);
        for (const int meshId:node.meshes) {
            const auto& mesh=asset.meshes.at(meshId);
            if (mesh.material<0) continue;
            const auto& material=asset.materials.at(mesh.material).name;
            const bool stop=(material=="Stop lens" || material=="Tail lens") &&
                (panel=="rear_deck" || panel=="bumper_rear");
            const bool head=(material=="Daytime ring" || material=="Head projector") &&
                (panel=="headlamp_neg" || panel=="headlamp_pos");
            const bool tail=material==(separate?"Stop lens":"Tail lens") &&
                (panel=="taillamp_neg" || panel=="taillamp_pos");
            if (!stop && !head && !tail) continue;
            if (stop) result[level].onBumper=panel=="bumper_rear";
            auto& out=triangles[level][stop?2u:(head?3u:0u)+unsigned(panel.ends_with("_pos"))];
            const auto append=[&](const auto& vertex) {
                out.push_back(rf::transformPoint(transforms[i],vertex.p)-V3{0,0,massCenter});
            };
            if (mesh.indices.empty()) for (const auto& vertex:mesh.vertices) append(vertex);
            else for (unsigned index:mesh.indices) append(mesh.vertices.at(index));
        }
    }
    for (unsigned i=0;i<vehicleMeshLods;++i) {
        for (unsigned j=0;j<2;++j) {
            result[i].side[j]=sampleLens(triangles[i][j]);
            result[i].front[j]=sampleLens(triangles[i][3+j],true);
        }
        result[i].stop=sampleLens(triangles[i][2]);
    }
    return result;
}

float VehicleLamp::radius() const {
    return std::max(.009f,std::min(rf::length(span),rf::length(crossSpan)));
}

VehicleLamps readVehicleLamps(const jsd::SceneAsset& asset,float massCenter) {
    constexpr std::array<std::string_view,unsigned(VehicleLampKind::Count)> types{
        "head","tail","reverse","front_signal","rear_signal"};
    VehicleLamps lamps{};
    const auto transforms=jsd::sampleAnimation(asset,-1,0.f);
    unsigned found=0;
    for (std::size_t i=0;i<asset.nodes.size();++i) {
        std::string_view name=asset.nodes[i].name;
        if (!name.starts_with("Optics/")) continue;
        if (std::any_of(asset.lights.begin(),asset.lights.end(),
                        [i](const auto& source){return source.node==i;})) continue;
        name.remove_prefix(7);
        if (name.size()<3 || name[0]<'0' || name[0]>=char('0'+vehicleMeshLods) || name[1]!='/')
            throw std::runtime_error("Invalid vehicle optic detail level "+asset.nodes[i].name);
        const auto level=unsigned(name[0]-'0');
        name.remove_prefix(2);
        const auto separator=name.find('/');
        const auto type=std::ranges::find(types,name.substr(0,separator));
        const auto bank=separator==name.npos?std::string_view{}:name.substr(separator+1);
        if (type==types.end() || (bank!="pos" && bank!="neg"))
            throw std::runtime_error("Invalid vehicle optic locator "+asset.nodes[i].name);
        const unsigned side=bank=="pos"?1u:0u;
        const unsigned index=unsigned(type-types.begin());
        const unsigned bit=1u<<(2u*(level*types.size()+index)+side);
        if (found&bit) throw std::runtime_error("Duplicate vehicle optic locator "+asset.nodes[i].name);
        found|=bit;
        const auto& transform=transforms[i];
        auto& lamp=lamps[level][index][side];
        lamp.position=rf::transformPoint(transform,{})-rf::V3{0.f,0.f,massCenter};
        lamp.normal=rf::normalized(rf::transformVector(transform,{0,0,1}));
        lamp.span=rf::transformVector(transform,{1,0,0});
        lamp.crossSpan=rf::transformVector(transform,{0,1,0});
        const float facing=(index==unsigned(VehicleLampKind::Head) ||
            index==unsigned(VehicleLampKind::FrontSignal))?1.f:-1.f;
        if (lamp.normal.z*facing<=.10f || rf::length(lamp.span)<.007f ||
            rf::length(lamp.crossSpan)<.005f || lamp.position.x*(side?1.f:-1.f)<=0.f)
            throw std::runtime_error("Invalid fitted light position or axes for "+asset.nodes[i].name);
    }
    static_assert(2u*types.size()*vehicleMeshLods<32u);
    if (found!=(1u<<(2u*types.size()*vehicleMeshLods))-1u)
        throw std::runtime_error("Vehicle GLB is missing fitted headlight, taillight, reverse or indicator locators");
    return lamps;
}

} // namespace relay
