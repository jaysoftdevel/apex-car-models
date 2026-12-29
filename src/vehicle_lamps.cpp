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
    if (asset.lights.empty()) return;
    const auto pose=jsd::sampleAnimation(asset,-1,0.f,false);
    sources_.reserve(asset.lights.size());
    for (const auto& entry:asset.lights) {
        Source src;
        src.light=rf::gfx::transformPunctual(entry.light,pose.at(entry.node));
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
        } else if (has(" head")||has("headlight")||has("headlamp")||has("low_beam")||has("high_beam")) {
            src.control=Control::Running;
            src.lens=VehicleLampKind::Head;
        }
        src.onIntensity=src.light.intensity;
        if (src.control!=Control::Always && src.onIntensity==0.f &&
            meta.contains("onIntensityCd") && meta.at("onIntensityCd").is_number()) {
            const auto peak=meta.at("onIntensityCd").get<float>();
            if (std::isfinite(peak) && peak>0.f) src.onIntensity=peak;
        }
        sources_.push_back(src);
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

rf::Color VehicleLightRig::lens(VehicleLampKind kind,unsigned bank,VehicleLampState state,bool stop) const {
    rf::Color result{0,0,0,1};
    for (const auto& src:sources_) {
        if (src.lens!=kind || (!stop && bank!=src.bank) || (stop && src.control!=Control::Brake)) continue;
        if (intensity(src,state)<=0.f) continue;
        result.r=std::max(result.r,src.light.color.r);
        result.g=std::max(result.g,src.light.color.g);
        result.b=std::max(result.b,src.light.color.b);
    }
    return result;
}


namespace {
using rf::V3;

BrakeLens sampleLens(const std::vector<V3>& triangles) {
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
    const unsigned slices=std::clamp(unsigned(std::ceil(width/.031f)),3u,unsigned(lens.sections.size()));
    lens.pitch=width/float(slices);
    float thick=0.f;
    for (unsigned s=0;s<slices;++s) {
        const float u=(horizontal?x0:y0)+(float(s)+.5f)*lens.pitch;
        float lo=1.e6f,hi=-1.e6f,z=1.e6f;
        // Intersect triangles rather than counting vertices. This covers
        // long two-triangle strips and leaves actual breaks between LEDs.
        for (std::size_t t=0;t+2<triangles.size();t+=3) for (unsigned edge=0;edge<3;++edge) {
            const V3 a=triangles[t+edge],b=triangles[t+(edge+1)%3];
            const float ua=along(a),ub=along(b);
            if ((ua<u)==(ub<u)) continue;
            const auto p=rf::mix(a,b,(u-ua)/(ub-ua));
            lo=std::min(lo,across(p));
            hi=std::max(hi,across(p));
            z=std::min(z,p.z);
        }
        if (hi<lo) continue;
        const float v=(lo+hi)*.5f;
        lens.sections[lens.count++]={horizontal?V3{u,v,z}:V3{v,u,z},hi-lo};
        thick+=hi-lo;
    }
    if (lens.count) {
        const V3 first=lens.sections[0].point,last=lens.sections[lens.count-1].point;
        lens.centre=(first+last)*.5f;
        lens.centre.z=lens.sections[lens.count/2].point.z;
        const V3 axis=horizontal?V3{1,0,0}:V3{0,1,0};
        lens.span=(last-first+axis*lens.pitch)*.5f;
        const auto cross=rf::normalized(rf::cross(lens.span,V3{0,0,-1}));
        lens.crossSpan=cross*std::max(.004f,thick/(2.f*float(lens.count)));
    }
    return lens;
}
} // namespace

BrakeLenses readBrakeLenses(const jsd::SceneAsset& asset,float massCenter) {
    BrakeLenses result{};
    const auto transforms=jsd::sampleAnimation(asset,-1,0.f);
    std::array<std::array<std::vector<V3>,3>,vehicleMeshLods> triangles;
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
            const bool stop=material=="Stop lens" || (material=="Tail lens" &&
                (panel=="rear_deck" || panel=="bumper_rear"));
            if (!stop && (material!="Tail lens" || (panel!="taillamp_neg" && panel!="taillamp_pos"))) continue;
            if (stop) result[level].onBumper=panel=="bumper_rear";
            auto& out=triangles[level][stop?2u:unsigned(panel=="taillamp_pos")];
            const auto append=[&](const auto& vertex) {
                out.push_back(rf::transformPoint(transforms[i],vertex.p)-V3{0,0,massCenter});
            };
            if (mesh.indices.empty()) for (const auto& vertex:mesh.vertices) append(vertex);
            else for (unsigned index:mesh.indices) append(mesh.vertices.at(index));
        }
    }
    for (unsigned i=0;i<vehicleMeshLods;++i) {
        for (unsigned j=0;j<2;++j) result[i].side[j]=sampleLens(triangles[i][j]);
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
