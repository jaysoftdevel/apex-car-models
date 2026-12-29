#pragma once

#include <jsd/assets.hpp>

#include <array>

namespace relay {

enum class VehicleLampKind : unsigned { Head, Tail, Reverse, FrontSignal, RearSignal, Count };

struct VehicleLampState {
    bool running{},brake{},reverse{};
    unsigned indicators{};
};

// Preserve every instance. Only the optional lens display maps to a fixed pair
// of banks. A dark/unrecognized emitter still owns the rig and vetoes fallback.
class VehicleLightRig {
public:
    explicit VehicleLightRig(const jsd::SceneAsset&);
    bool authored() const { return !sources_.empty(); }
    size_t size() const { return sources_.size(); }
    rf::gfx::Light sample(size_t index,const rf::Mat4& chassis,VehicleLampState) const;
    rf::Color lens(VehicleLampKind,unsigned bank,VehicleLampState,bool stop=false) const;
private:
    enum class Control { Always, Running, Tail, Brake, Reverse, Indicator };
    struct Source {
        rf::gfx::Light light;
        Control control{Control::Always};
        VehicleLampKind lens{VehicleLampKind::Count};
        unsigned bank{},signalMask{};
        float onIntensity{};
    };
    float intensity(const Source&,VehicleLampState) const;
    std::vector<Source> sources_;
    bool separateBrake_{};
};

struct VehicleLamp {
    rf::V3 position{}, normal{}, span{}, crossSpan{};
    float radius() const;
};

constexpr unsigned vehicleMeshLods=3;
using VehicleLamps=std::array<std::array<std::array<VehicleLamp,2>,unsigned(VehicleLampKind::Count)>,
    vehicleMeshLods>;

// Emissive lens cross sections, measured once in chassis coordinates.
// The separate stop strip can be mounted on the deck or bumper.
struct BrakeLens {
    struct Section { rf::V3 point; float thickness; };
    std::array<Section,24> sections{};
    unsigned count{};
    float pitch{};
    rf::V3 centre{},span{},crossSpan{};
};
struct BrakeGeometry {
    std::array<BrakeLens,2> side{};
    BrakeLens stop{};
    bool onBumper{};
};
using BrakeLenses=std::array<BrakeGeometry,vehicleMeshLods>;
BrakeLenses readBrakeLenses(const jsd::SceneAsset&,float massCenter);

// Origin and light-source dimensions come from locators baked into the same
// chassis coordinates as the moulded covers and emissive elements.
VehicleLamps readVehicleLamps(const jsd::SceneAsset&,float massCenter);

} // namespace relay
