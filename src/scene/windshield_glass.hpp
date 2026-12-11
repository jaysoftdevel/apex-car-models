#pragma once

#include "vehicle_art.hpp"

#include <algorithm>
#include <limits>

namespace relay::scene_detail {

// Keep four authored points from the highest-detail front glass. Use the actual
// depth of each point so a raked windshield projects correctly from the driver's seat.
inline std::optional<std::array<V3,4>> frontGlassCorners(const jsd::SceneAsset& asset,float massCenter) {
    constexpr std::string_view glazing[]{"LOD0/windshield","LOD1/windshield","LOD2/windshield"};
    for (const auto name:glazing) {
        std::vector<V3> points;
        std::optional<std::vector<Mat4>> transforms;
        for (std::size_t n=0;n<asset.nodes.size();++n) {
            const auto& node=asset.nodes[n];
            if (node.name!=name || node.meshes.empty()) continue;
            if (!transforms) transforms=jsd::sampleAnimation(asset,-1,0.f);
            for (const int index:node.meshes)
                for (const auto& vertex:asset.meshes.at(index).vertices)
                    points.push_back(rf::transformPoint((*transforms)[n],vertex.p));
        }
        if (points.empty()) continue;

        const auto [left,right]=std::ranges::minmax_element(points,{},&V3::x);
        const auto [bottom,top]=std::ranges::minmax_element(points,{},&V3::y);
        const float width=right->x-left->x,height=top->y-bottom->y;
        if (width<.12f || height<.05f) continue;

        std::array<V3,4> corners{};
        std::array<float,4> distances;
        distances.fill(std::numeric_limits<float>::max());
        for (const auto point:points) {
            const float x=(point.x-left->x)/width,y=(point.y-bottom->y)/height;
            const std::array squared{
                x*x+(1.f-y)*(1.f-y),(1.f-x)*(1.f-x)+(1.f-y)*(1.f-y),
                x*x+y*y,(1.f-x)*(1.f-x)+y*y};
            for (std::size_t i=0;i<corners.size();++i) if (squared[i]<distances[i]) {
                distances[i]=squared[i];
                corners[i]=point-V3{0.f,0.f,massCenter};
            }
        }
        return corners;
    }
    return std::nullopt;
}

} // namespace relay::scene_detail
