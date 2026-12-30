#pragma once

#include <jsd/assets.hpp>

#include <array>

namespace relay {

enum class VehicleLampKind : unsigned { Head, Tail, Reverse, FrontSignal, RearSignal, Count };

// Shared by emissive lenses, near halos and unresolved traffic lamps.
// Keep this display gain separate from the KHR light's candela and range.
inline constexpr float brakeGlowGain=1.50f;

struct VehicleLampState {
    bool running{},brake{},reverse{};
    unsigned indicators{};
};

// Retain the full source list for lens control, inspection and exact light
// transforms. A dark or unrecognized rig still vetoes generated lights.
enum class LensCircuit { Combined, Guide, Projector, Tail, Brake, HighStop };
class VehicleLightRig {
public:
    explicit VehicleLightRig(const jsd::SceneAsset&);
    // sample() retains the raw KHR photometry. Only this render path folds
    // auxiliary passes into the physical projector at each headlamp.
    rf::gfx::Light rendered(size_t index,const rf::Mat4& chassis,VehicleLampState,bool traffic,
                            float rearFade=1.f,float frontFade=1.f,float rearReach=0.f) const;
    bool separateStopCells() const { return segmentedBrake_ || discreteStops_; }
    bool authored() const { return !sources_.empty(); }
    size_t size() const { return sources_.size(); }
    rf::gfx::Light sample(size_t index,const rf::Mat4& chassis,VehicleLampState) const;
    // Two outboard housings and an independent high stop. These are
    // energy-preserving substitutes only while the emitters are unresolved.
    const rf::gfx::Light& rearBank(unsigned bank,VehicleLampState state) const {
        return rear_[unsigned(state.running)+2u*unsigned(state.brake)].at(bank);
    }
    rf::Color lens(VehicleLampKind,unsigned bank,VehicleLampState,LensCircuit=LensCircuit::Combined) const;
private:
    enum class Control { Always, Running, Tail, Brake, Reverse, Indicator };
    struct Source {
        rf::gfx::Light light;
        Control control{Control::Always};
        VehicleLampKind lens{VehicleLampKind::Count};
        unsigned bank{},signalMask{};
        float onIntensity{};
        LensCircuit element{LensCircuit::Combined};
    };
    float intensity(const Source&,VehicleLampState) const;
    void prepareRearBanks();
    std::array<std::array<rf::gfx::Light,3>,4> rear_{};
    std::vector<Source> sources_;
    std::array<size_t,2> projector_{size_t(-1),size_t(-1)};
    bool separateBrake_{};
    bool segmentedBrake_{},segmentedHead_{},discreteStops_{};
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
    std::array<Section,64> sections{};
    struct Patch { rf::V3 point,span,crossSpan; float weight; };
    // Small integration budget per housing. Independent rows stay distinct.
    std::array<Patch,10> patches{};
    unsigned patchCount{};
    unsigned count{};
    float pitch{};
    rf::V3 centre{},span{},crossSpan{};

    // Crossfade to the same bank's fitted aperture in the distance. The
    // sum of all weights is one, even halfway through the transition.
    template<class Emit>
    void emit(const VehicleLamp& bank,float detail,Emit submit) const {
        if (!patchCount) detail=0.f;
        if (detail<1.f) submit(Patch{bank.position,bank.span,bank.crossSpan,1.f-detail},0u);
        if (detail<=0.f) return;
        for (unsigned i=0;i<patchCount;++i) {
            auto patch=patches[i];
            patch.weight*=detail;
            submit(patch,i+1u);
        }
    }
};
struct BrakeGeometry {
    std::array<BrakeLens,2> side{},front{};
    BrakeLens stop{};
    bool onBumper{};
    // Authored brake-only emission for the two banks and centre stop.
    std::array<rf::Color,3> brakeTint{};
};
using BrakeLenses=std::array<BrakeGeometry,vehicleMeshLods>;
BrakeLenses readBrakeLenses(const jsd::SceneAsset&,float massCenter,const VehicleLightRig&);
inline BrakeLenses readBrakeLenses(const jsd::SceneAsset& asset,float massCenter) {
    return readBrakeLenses(asset,massCenter,VehicleLightRig(asset));
}

// Origin and light-source dimensions come from locators baked into the same
// chassis coordinates as the moulded covers and emissive elements.
VehicleLamps readVehicleLamps(const jsd::SceneAsset&,float massCenter);

} // namespace relay
