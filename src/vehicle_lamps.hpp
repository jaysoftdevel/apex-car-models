#pragma once

#include <jsd/assets.hpp>

#include <array>

namespace relay {

enum class VehicleLampKind : unsigned { Head, Tail, Reverse, FrontSignal, RearSignal, Count };

struct VehicleLamp {
    rf::V3 position{}, normal{}, span{}, crossSpan{};
    float radius() const;
};

constexpr unsigned vehicleMeshLods=3;
using VehicleLamps=std::array<std::array<std::array<VehicleLamp,2>,unsigned(VehicleLampKind::Count)>,
    vehicleMeshLods>;

// Origin and light-source dimensions come from locators baked into the same
// chassis coordinates as the moulded covers and emissive elements.
VehicleLamps readVehicleLamps(const jsd::SceneAsset&,float massCenter);

} // namespace relay
