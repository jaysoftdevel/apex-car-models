#include "vehicle_lamps.hpp"

#include <algorithm>
#include <array>
#include <stdexcept>
#include <string_view>

namespace relay {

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
