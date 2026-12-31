#pragma once

#include "roadside_audio.hpp"
#include "weather_synth.hpp"

#include <jsd/pcm_audio.hpp>
#include <frontier/math.hpp>
#include <array>
#include <atomic>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

namespace relay {
enum class CarClass;
enum class RoadsideKind;
inline constexpr unsigned vehicleAudioCars=8,vehicleAudioWheels=4;
inline constexpr unsigned engineLayerLimit=12;
inline constexpr unsigned roadLayerCount=3;
inline constexpr float trafficRoadAudioRange=92.f;
enum class VehicleEffect { Skid, Brake, Scrape, Wind, Rain, Light, Medium, Heavy, Countdown, Start,
    Rolling, Gravel, Spray, HornShort, HornLong, Count };
enum class EngineTone : unsigned { Coast=1, Pull=2, Both=3 };
enum class ExhaustLayout { Inline, SplitBank, Flat, CrossPlane };

struct EngineLoop {
    jsd::audio::PcmBuffer pcm;
    float baseRpm{};
    EngineTone tone=EngineTone::Both;
    float trim=1.f,rms{};
};
struct EngineVoicing {
    float displacementLitres{}, gain=1.f, body=1.f, brightness=1.f, intake{};
    unsigned firingOrder{};
    float idlePulse{};
    ExhaustLayout layout=ExhaustLayout::Inline;
    float shiftCut=.62f,liftGain=1.f;
};
// Derived once from the same model data that drives the torque curve.
// firingOrder in EngineVoicing is the count of exhaust pulses per 720°.
struct ExhaustResonance { float a{},b{},drive{}; };
enum class PipeLayout { Single, Dual, H, X };
struct EngineSynthesis {
    bool active{},electric{},rotary{},twinTurbo{},fourBanks{};
    float idle{},redline{},valveFlow{},specificOutput{},turboBar{};
    float compressorRatio=.215f,chargerGain=1.f;
    PipeLayout pipes=PipeLayout::Single;
    float pipeLengthMm=2300.f,pipeDiameterMm=58.f,headerSpreadMm=150.f,muffling=.5f,overrun=.25f;
    // Prepared on the control thread. All delays are fractional output frames.
    float spreadFrames{},scatterFrames{},bankOffset{},bankBias{},decay{},rise{},dc{},edge{},airScale{};
    std::array<ExhaustResonance,5> modes{};
    ExhaustResonance knock{};
};
struct EngineAudioProfile {
    std::vector<EngineLoop> layers;
    EngineLoop lift;
    bool w16{};
    EngineVoicing voicing;
    EngineLoop neutral;
    EngineSynthesis synth{};
};
EngineAudioProfile loadEngineAudioProfile(const std::filesystem::path& directory);
EngineAudioProfile loadCarEngineAudioProfile(const std::filesystem::path& engines,CarClass);

struct VehicleAudioAssets {
    std::vector<EngineAudioProfile> engines;
    std::array<jsd::audio::PcmBuffer,unsigned(VehicleEffect::Count)> effects;
    RoadsideSounds roadside;
};

struct TireAudioPhysics {
    rf::V3 position;
    float slip{},brakingForce{}; // Normalized by slip speed and nominal tire load.
    float rollingSpeed{},contactLoad{},loose{},waterDepth{},roughness{},absRelease{};
};
struct VehicleAudioPhysics {
    rf::V3 position,scrapePosition;
    float rpm{},idleRpm{},throttle{},load{},shift{},engineGain{},scrapeSpeed{};
    unsigned profile{};
    std::array<TireAudioPhysics,vehicleAudioWheels> tires{};
    bool electric{};
    rf::V3 velocity{};
    int gear=1;
    float boost{},damage{},superchargerPressureBar{}; // damage = normalized engine distress
    std::uint64_t identity{};
    rf::V3 inductionOffset{};
    float superchargerCapacityBar{};
    bool ambientTraffic{};
    float occlusion{};
    float injection{};
};
struct ImpactAudioPhysics {
    rf::V3 position;
    float impulseNs{};
    float wallMetal=-1.f; // Negative for ordinary crash events.
};
struct WallAudioPhysics {
    rf::V3 point{};
    float slipMps{},load{},metal{},wetness{};
};
struct HornAudioPhysics {
    rf::V3 position;
    unsigned driverId{};
    bool impact{};
};
struct RoadsideAudioPhysics {
    rf::V3 position,velocity;
    float energy{};
    RoadsideKind kind{};
    bool broke{};
};
struct VehicleAudioFrame {
    rf::V3 listener{},right{1,0,0};
    std::span<const VehicleAudioPhysics> vehicles;
    std::span<const ImpactAudioPhysics> impacts{};
    float rain{},wind{},volume=1.f;
    std::uint32_t generation{};
    bool cabin{};
    rf::V3 listenerVelocity{};
    std::span<const HornAudioPhysics> horns{};
    std::optional<rf::V3> playerHorn{};
    std::span<const RoadsideAudioPhysics> roadside{};
    float enclosure{};
    WallAudioPhysics wall{};
    float tunnel{}; // Surveyed portal coverage, independent of nearby walls.
};

struct StereoGain { float left{},right{}; };
struct WallMixState {
    StereoGain gain;
    float slipMps{},load{},metal{},brightness{};
};
struct TireMixState {
    StereoGain skid,brake;
    float pitch=1.f,brakePitch=1.f;
};
struct VehicleMixState {
    std::array<TireMixState,vehicleAudioWheels> tires{};
    std::array<StereoGain,roadLayerCount> road{};
    StereoGain engine,scrape,induction,charger,bypass;
    StereoGain nitrous;
    float injection{},nitrousFilter{};
    float rpm{},power{},filter{},warmth{},bass{},doppler=1.f,roadPitch=1.f;
    float roadCutoff=1.f;
    float intakeAir{},chargerHz{},idlePulse{},idleBody{};
    float neutral{},neutralFilter{},release{},damage{};
    unsigned profile=~0u;
    std::uint64_t identity{};
    bool chargerInstalled{};
};
struct VehicleAudioSnapshot {
    std::array<VehicleMixState,vehicleAudioCars> cars{};
    float rain{},wind{},volume=1.f;
    std::uint32_t generation{};
    bool running{};
    bool cabin{};
    StereoGain playerHorn;
    unsigned playerHornProfile=~0u;
    float enclosure{};
    WallMixState wall{};
    float tunnelSend{};
};

using AtomicVehicleState=jsd::audio::RealtimeSnapshot<VehicleAudioSnapshot>;

enum class VehicleAudioMode { Gameplay, Preview };

class VehicleAudio {
public:
    explicit VehicleAudio(VehicleAudioAssets,VehicleAudioMode mode=VehicleAudioMode::Gameplay);
    // Configure while the device is stopped. Call all other producer methods
    // on the same thread. Mix belongs exclusively to the raw device callback.
    void setSampleRate(unsigned);
    void updateVehicleAudio(float dt,const VehicleAudioFrame& physics) noexcept;
    void silence(std::uint32_t generation,float volume) noexcept;
    void cue(bool start,std::uint32_t generation) noexcept;
    void mix(std::span<float> interleavedStereo) noexcept;

private:
    struct Event {
        const jsd::audio::PcmBuffer* pcm{};
        StereoGain gain;
        float pitch=1.f;
        std::uint32_t generation{};
        float wallMetal=-1.f;
    };
    struct TireVoice {
        jsd::audio::PcmVoice skid,brake;
        StereoGain skidGain,brakeGain;
        float pitch=1.f,brakePitch=1.f;
    };
    struct EngineBand {
        jsd::audio::PcmVoice playback;
        double framesPerCycle{};
        float gain{},target{};
    };
    struct LoopVoice {
        jsd::audio::PcmVoice playback;
        StereoGain gain;
    };
    struct VehicleVoice {
        std::array<EngineBand,engineLayerLimit> engine;
        std::array<unsigned,engineLayerLimit> audibleBands{};
        jsd::audio::LoopTone filter;
        jsd::audio::OnePole bassLow,bassSub;
        jsd::audio::PcmVoice neutralPlayback;
        jsd::audio::OnePole neutralTone;
        std::array<TireVoice,vehicleAudioWheels> tires{};
        std::array<LoopVoice,roadLayerCount> road;
        std::array<jsd::audio::OnePole,2> roadTone;
        jsd::audio::PcmVoice scrape;
        StereoGain engineGain,scrapeGain,scrapeStep,last,tail,intakeGain,chargerGain,bypassGain;
        double cycles{};
        float rpm{},power{},alpha{},warmth{},bass{},doppler=1.f,roadPitch=1.f;
        float roadCutoff=1.f;
        float intakeAir{},chargerPhase{},chargerHz{},airSlow{},airFast{},combustionDrift{},idlePulse{},idleBody{};
        float neutral{},neutralAlpha{},release{},damage{};
        struct ExhaustVoice {
            // Queue individual port arrivals. Even the longest unequal header
            // plus combustion scatter fits at 192 kHz. No per-event allocations.
            std::array<float,1024> arrivals{};
            unsigned cursor{};
            float previous=1.f,slow{},fast{},dc{},flutter{},overrun{};
            bool primed{};
            void emit(float delay,float energy) noexcept {
                const auto frames=unsigned(delay);
                const float end=energy*(delay-float(frames));
                arrivals[(cursor+frames)&1023u]+=energy-end;
                arrivals[(cursor+frames+1u)&1023u]+=end;
            }
        } pulse;
        struct Resonator {
            float x1{},x2{},y1{},y2{};
            float process(float x,ExhaustResonance c) noexcept {
                const float y=c.drive*(x-x2)+c.a*y1+c.b*y2;
                x2=x1;
                x1=x;
                y2=y1;
                y1=y;
                return y;
            }
        };
        std::array<Resonator,5> tract{};
        Resonator knock{};
        struct NitrousVoice {
            StereoGain gain;
            Resonator rush,spray;
            jsd::audio::OnePole tone,body;
            float valve{},pressure{};
            std::uint32_t noise=1u;
        } nitrous;
        std::uint32_t noise=1u;
        float blendPower{},blendGain=1.f,blendTarget=1.f;
        unsigned bandFrames{},bandCount{};
        unsigned scrapeRelease{},tailFrames{};
        unsigned profile=~0u;
        std::uint64_t identity{};
    };
    struct EngineControls {
        float peakThrottle{},liftCooldown{},pressureBar{},bypass{},spool{};
        bool liftArmed{};
        unsigned profile=~0u;
        std::uint64_t identity{};
    };
    struct HitVoice {
        jsd::audio::PcmVoice voice;
        const jsd::audio::PcmBuffer* pcm{};
        StereoGain gain;
        double step{};
        unsigned age{};
        std::uint32_t generation{};
    };
    struct TunnelReverb {
        // Four staggered paths share one ring cursor. Storage is allocated
        // only while the device is stopped.
        std::vector<std::array<float,4>> history;
        std::array<unsigned,4> delay{};
        std::array<float,4> damped{};
        std::size_t cursor{},valid{};
        StereoGain sub{};
        float wet{},attack{},release{},damping{},rumbleCutoff{};
        void configure(unsigned rate);
        void reset() noexcept;
        void mix(std::span<float> stereo,float send) noexcept;
    };
    struct WallMode {
        float a{},b{},drive{};
    };
    struct WallVoice {
        WallMixState slide;
        StereoGain strike;
        float struckMetal{},ridge{},ridgeLeft{},scratch{},scratchLeft{},flex{},flexTarget{};
        float previous{},older{};
        std::array<float,6> y1{},y2{};
        std::uint32_t random=0xf80126d9u;
    };

    void push(Event) noexcept;
    bool pop(Event&) noexcept;
    const jsd::audio::PcmBuffer& effect(VehicleEffect id) const { return assets_.effects[unsigned(id)]; }
    void play(Event) noexcept;
    void resetVoice(VehicleVoice&,const VehicleMixState&,unsigned index) noexcept;
    void updateEngineBands(VehicleVoice&,std::span<const EngineLoop>) const noexcept;
    float exhaustSound(VehicleVoice&,const EngineAudioProfile&,double step,float air) const noexcept;
    void mixVehicle(VehicleVoice&,const VehicleMixState&,std::span<float>) noexcept;
    void mixHits(std::span<float>) noexcept;
    void mixWall(std::span<float>) noexcept;
    void mixPlayerHorn(std::span<float>) noexcept;
    void mixAmbient(std::span<float>) noexcept;
    void mixEnclosure(std::span<float>) noexcept;

    static constexpr std::uint32_t eventCapacity=64;
    VehicleAudioAssets assets_;
    std::vector<jsd::audio::PcmBuffer> playerHorns_;
    AtomicVehicleState mailbox_;
    alignas(64) std::atomic<std::uint32_t> eventWrite_{0};
    alignas(64) std::atomic<std::uint32_t> eventRead_{0};
    std::array<Event,eventCapacity> events_{};
    std::array<VehicleVoice,vehicleAudioCars> voices_{};
    std::array<HitVoice,16> hits_{};
    WallVoice wall_;
    std::array<WallMode,6> wallModes_{};
    float wallAttack_{},wallRelease_{},wallImpactDecay_{},wallRidgeDecay_{},wallScratchDecay_{},wallBend_{};
    VehicleAudioSnapshot targets_{};
    std::array<EngineControls,vehicleAudioCars> controls_{};
    std::uint32_t controlGeneration_{};
    std::uint32_t voiceGeneration_{};
    std::uint32_t impactNoise_=0xc74961d9u;
    std::array<jsd::audio::PcmVoice,2> ambient_{};
    jsd::audio::PcmVoice playerHornVoice_;
    StereoGain playerHornGain_;
    unsigned playerHornProfile_=~0u;
    jsd::audio::OnePole ambientTone_;
    WeatherSynth weatherSynth_;
    float volume_{},rain_{},wind_{},ambienceCutoff_{};
    std::array<double,roadLayerCount> roadRate_{};
    float skidRate_{},brakeRate_{},scrapeRate_{};
    float inverseRate_{},smoothGain_{},smoothPitch_{},smoothLoad_{},smoothPower_{},bodyCutoff_{};
    float bassLowCutoff_{},bassSubCutoff_{};
    float airSlow_{},airFast_{},combustionDrift_{};
    ExhaustResonance nitrousRush_{},nitrousSpray_{};
    float nitrousValve_{},nitrousLine_{};
    std::vector<StereoGain> acousticHistory_;
    std::array<unsigned,4> acousticDelays_{};
    std::size_t acousticCursor_{},acousticHistoryCount_{};
    StereoGain acousticLow_;
    float acousticWet_{},acousticPole_{},acousticBlend_{};
    TunnelReverb tunnel_;
    jsd::audio::StereoPeakLimiter limiter_;
    unsigned rate_=48000,releaseFrames_{},startFrames_{},bandInterval_{};
};
}
