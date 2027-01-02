#pragma once

#include "track.hpp"
#include <jsd/physics.hpp>
#include <apex_glb_catalog.hpp>
#include <algorithm>
#include <iosfwd>
#include <optional>

namespace relay {
enum class CarClass { Boss302, GtrR35, ChallengerHellcat, AcuraNsx, Chiron300Plus, AudiTtRs, CorvetteC7, SupraA90, Nissan350z, ClassicHatchback, AudiRs7, HondaPrelude, ToyotaCorolla, HondaCivicFk8, PorscheCarrera2, NissanSkylineR34, TeslaModelSP100d, Nissan300zx, PorscheCaymanGt4, MercedesAmgGtR, SupraA80,
    QuarryRs, Ironwood57, MeridianR6, VeloraGt, CipherGt, ArgentX10, VesperR, CalderaR=29,
    AsterGts=51, LumenS4, CamaroV8, SolsticeGt, SolsticeR, Count=glb::first+glb::entries.size(),
    GritlineCompact, GritlineSedan, GritlineWagon, GritlineRoadster, GritlineVan, GritlinePickup, GritlineLorry, Portliner, FirstNpc, ModelCount=FirstNpc+glb::npc.size() };
// Count is the persistent catalog boundary. Traffic-only IDs never enter player saves.
inline constexpr unsigned carCount=unsigned(CarClass::Count);
inline constexpr unsigned carModelCount=unsigned(CarClass::ModelCount);
inline constexpr unsigned legacyCarCount=unsigned(CarClass::QuarryRs);
// Save IDs stay fixed. Slot 28 was withdrawn in 0.1.40 and 30-50 in prior releases.
// Only dense tables (audio, panel layout and the import catalogue) skip the holes.
inline constexpr unsigned retiredFastbackSlot=28u;
inline constexpr unsigned retiredConceptFirst=30u;
inline constexpr unsigned retiredConceptEnd=unsigned(CarClass::AsterGts);
inline constexpr unsigned retiredConceptSlots=1u+retiredConceptEnd-retiredConceptFirst;
static_assert(glb::first==unsigned(CarClass::SolsticeR)+1u);
inline constexpr unsigned builtinFactoryCount=glb::first-retiredConceptSlots;
constexpr bool glbSlot(CarClass model) {
    return unsigned(model)>=glb::first && unsigned(model)<carCount;
}
inline constexpr unsigned firstNpc=unsigned(CarClass::FirstNpc);
constexpr bool npcGlb(CarClass model) {
    return unsigned(model)>=firstNpc && unsigned(model)<carModelCount;
}
constexpr const glb::Entry& vehicleEntry(CarClass model) {
    return npcGlb(model)?glb::npc.at(unsigned(model)-firstNpc):glb::entries.at(unsigned(model)-glb::first);
}
constexpr bool publicTransport(CarClass model) {
    return npcGlb(model) && vehicleEntry(model).publicTransport;
}
constexpr unsigned truckSize(CarClass model) {
    if (npcGlb(model)) return vehicleEntry(model).trafficSize;
    return model==CarClass::Portliner?2u:model==CarClass::GritlineLorry?1u:0u;
}
constexpr bool activeGlbCar(CarClass model) {
    if (npcGlb(model)) return true;
    return glbSlot(model) && !glb::entries[unsigned(model)-glb::first].stem.empty();
}
inline constexpr unsigned factoryCarCount=carCount-retiredConceptSlots;
constexpr bool retiredConcept(unsigned slot) {
    return slot==retiredFastbackSlot || (slot>=retiredConceptFirst && slot<retiredConceptEnd);
}
constexpr unsigned factoryCarIndex(CarClass model) {
    const unsigned slot=unsigned(model);
    if (retiredConcept(slot) || slot>=carCount) return factoryCarCount;
    return slot>=retiredConceptEnd ? slot-retiredConceptSlots : slot-unsigned(slot>retiredFastbackSlot);
}
constexpr CarClass factoryCarAt(unsigned index) {
    const unsigned slot=index+unsigned(index>=retiredFastbackSlot);
    return CarClass(slot>=retiredConceptFirst ? index+retiredConceptSlots : slot);
}
static_assert([] {
    for (unsigned i=0;i<factoryCarCount;++i)
        if (factoryCarIndex(factoryCarAt(i))!=i) return false;
    return true;
}());
inline constexpr std::array stockCalibrationCars{CarClass::HondaPrelude,CarClass::QuarryRs,CarClass::Ironwood57,
    CarClass::MeridianR6,CarClass::VeloraGt,CarClass::CipherGt,CarClass::ArgentX10,
    CarClass::VesperR,CarClass::CalderaR,CarClass::ClassicHatchback,CarClass::AsterGts,
    CarClass::LumenS4,CarClass::CamaroV8,CarClass::SolsticeGt,CarClass::SolsticeR};
// The generated inventory alone decides which slots can be selected. Historical
// slots still have calibration data so older saves can be decoded safely.
static_assert(!glb::players.empty());
inline constexpr auto playableCars=[] {
    std::array<CarClass,glb::players.size()> models{};
    for (unsigned i=0;i<models.size();++i) models[i]=CarClass(glb::players[i]);
    return models;
}();
constexpr bool playableCar(CarClass model) {
    for (auto active:playableCars) if (active==model) return true;
    return false;
}
inline constexpr auto productionCar=playableCar(CarClass::HondaPrelude)?CarClass::HondaPrelude:playableCars.front();
inline constexpr auto careerStarterCar=playableCar(CarClass::ClassicHatchback)?CarClass::ClassicHatchback:playableCars.front();
constexpr bool importedCar(CarClass model) {
    return model>=CarClass::QuarryRs && playableCar(model);
}
constexpr bool trafficVariant(CarClass model) {
    return model>=CarClass::GritlineCompact && model<CarClass::ModelCount;
}
static_assert(glb::traffic.size()==firstNpc-unsigned(CarClass::GritlineCompact));
constexpr bool installedTraffic(CarClass model) {
    if (npcGlb(model)) return true;
    return trafficVariant(model) && glb::traffic[unsigned(model)-unsigned(CarClass::GritlineCompact)];
}
constexpr CarClass availableModel(CarClass preferred) {
    if (playableCar(preferred) || installedTraffic(preferred)) return preferred;
    if (trafficVariant(preferred)) {
        const auto ordinal=unsigned(preferred)-unsigned(CarClass::GritlineCompact);
        return playableCars[(ordinal+1u)%playableCars.size()];
    }
    return productionCar;
}
constexpr CarClass vehicleCalibrationFamily(CarClass model) {
    if (glbSlot(model)) return CarClass::QuarryRs;
    return trafficVariant(model)?CarClass::ClassicHatchback:model;
}
CarClass engineCalibration(CarClass);
unsigned importedCarPrice(CarClass);
std::string_view vehicleAssetStem(CarClass);

struct AeroSurface {
    // In SI units with height measured from the static contact plane. Positive coefficient means downforce.
    float area{}, coefficient{}, station{}, height{};
    float span{}, incidenceDegrees{};
};
enum AeroPart : unsigned { AeroBody, AeroFront, AeroFloor, AeroDiffuser, AeroRearWing, AeroPartCount };
struct AeroSideSurface {
    float area{};
    V3 center{};
};
struct AeroLayout {
    std::array<AeroSurface,AeroPartCount> surfaces;
    float floorClearance;
    bool activeRearWing = false;
    std::array<AeroSideSurface,2> sides{};
};
inline constexpr float wheelMountHeight=.035f;
inline constexpr unsigned chargingCentsPerKwh=36;
struct FactoryHardware {
    std::array<float,4> engineOutput{1.f,1.05f,1.13f,1.22f};
    float factoryWetGrip=1.f;
    std::array<float,2> rimDiameter{}, brakeDiameter{};
    float speedLimit{}; // Metres per second, zero where the stock limit is not modeled.
    float superchargerBoostBar{}; // Rated stock torque and power already include this boost.
};
inline constexpr Color jetBlack{.006f,.007f,.009f,1.f};
struct CarSpec {
    std::string_view name, category, drivetrain, description, reference;
    Color color;
    float mass, torque, torqueRpm, powerKw, powerRpm, idle, redline;
    float finalDrive, reverseRatio, frontDrive, frontWeight;
    float length, width, height, wheelbase, frontOverhang, halfHeight, ride;
    std::array<float,2> axleTrack, wheelRadii, treadWidths;
    float spring, grip, brakeTorque, dragArea, tank;
    std::array<float,9> gears;
    int gearCount, cylinders;
    float shiftSeconds;
    bool turbo;
    float steeringLockDegrees;
    AeroLayout aero;
    FactoryHardware upgrades{};
    std::string_view soundProfile;
    std::string_view selectorName;
    bool electric=false; // Stored energy and capacity use kWh for electric drive.
    // Points into the generated, immutable per-player catalogue. Traffic and
    // historical save slots can still rely on the built-in calibrations.
    const glb::CarStats* stats=nullptr;
    // Keep the factory livery above available independently of a JSON respray.
    Color defaultPaint=jetBlack;
    constexpr float operatingMass(float energy) const { return mass+(electric?0.f:energy*.745f); }
    // Long-wheelbase rigids need extra articulation over crests and on bank transitions.
    constexpr float bumpTravel() const { return wheelbase>5.f?.21f:.135f; }
    constexpr float reboundTravel() const { return wheelbase>5.f?.23f:.18f; }
    constexpr float axlePosition(bool front) const { return length*.5f-frontOverhang-(front?0.f:wheelbase); }
    constexpr float massCenter() const { return axlePosition(false)+wheelbase*frontWeight; }
    constexpr float track(bool front) const { return axleTrack[front?0:1]; }
    constexpr float radius(bool front) const { return wheelRadii[front?0:1]; }
    constexpr float tread(bool front) const { return treadWidths[front?0:1]; }
    constexpr V3 wheelMount(unsigned index) const {
        const bool front=index<2;
        return {(index%2?1.f:-1.f)*track(front)*.5f,wheelMountHeight,axlePosition(front)-massCenter()};
    }
};
const CarSpec& carSpec(CarClass car);

// These indices are shared by preference, career and session saves.
enum class BodyPart : unsigned {
    Hood=0, Skirts=1, FrontBumper=2, RearBumper=3, Exhaust=4, Rims=5, Tint=6, Underglow=7,
    Flares=8, Grille=9, Mirrors=10, Wing=11, Diffuser=12, Canards=13, RoofIntake=14,
    HoodLatches=15, SideVents=16, Count=17
};
inline constexpr unsigned originalBodyPartCount=11;
inline constexpr unsigned bodyPartCount=unsigned(BodyPart::Count);
inline constexpr unsigned bodyOptionCount=4;
// Leave all existing slots and factory IDs fixed. Hood 4..6 are intake
// versions of 1..3 and share the corresponding workshop grade.
constexpr unsigned bodyOptionsFor(BodyPart part) {
    return part==BodyPart::Hood?7u:bodyOptionCount;
}
constexpr unsigned bodyTierFor(BodyPart part,unsigned choice) {
    return part==BodyPart::Hood && choice>=4u && choice<=6u?choice-3u:choice;
}
static_assert(bodyOptionsFor(BodyPart::Hood)<=8u); // one byte for the purchase mask
constexpr bool bodyPartCoatable(BodyPart part) {
    return unsigned(part)<bodyPartCount && part!=BodyPart::Tint && part!=BodyPart::Underglow;
}
// Retain the single-byte part finish field used by all three save formats.
// 0..9 are the old supplier, factory and color IDs. 10 is woven carbon.
inline constexpr unsigned carbonFinishCode=10u;
constexpr bool carbonEligible(BodyPart part) {
    return part==BodyPart::FrontBumper || part==BodyPart::RearBumper || part==BodyPart::Skirts ||
           part==BodyPart::Wing || part==BodyPart::Hood || part==BodyPart::Flares;
}
struct BodyStyle {
    std::array<unsigned char,bodyPartCount> options{};
    unsigned char paint{};
    std::array<unsigned char,bodyPartCount> finishes{};
    unsigned operator[](BodyPart part) const { return options[unsigned(part)]; }
    unsigned finish(BodyPart part) const { return finishes[unsigned(part)]; }
    bool carbon(BodyPart part) const {
        return carbonEligible(part) && (*this)[part]!=0u && finish(part)==carbonFinishCode;
    }
    void setCarbon(BodyPart part,bool value) {
        if (carbonEligible(part)) finishes[unsigned(part)]=static_cast<unsigned char>(
            value && (*this)[part]?carbonFinishCode:0u);
    }
    void retainPaint() { options={}; finishes={}; }
    bool operator==(const BodyStyle&) const=default;
};

enum class UpgradePart { Engine, Transmission, Brakes, Tires, Suspension, Aero, Nitrous, Supercharger, Count };
enum class UpgradeTier { Factory, Street, Performance, Racing };
inline constexpr unsigned upgradePartCount=unsigned(UpgradePart::Count);
inline constexpr std::array<std::string_view,upgradePartCount> upgradeParts{
    "Engine","Transmission","Brakes","Tires","Suspension","Aerodynamics","Nitrous","Supercharger"};
inline constexpr std::array<std::string_view,4> upgradeTiers{"Factory","Street","Performance","Racing"};

struct Tune {
    unsigned power = 0, aero = 1, efficiency = 1;
    std::array<UpgradeTier,upgradePartCount> parts{};
    bool operator==(const Tune&) const=default;
};
struct Setup {
    float torque{}, finalDrive{}, dragArea{}, aeroTrim{}, consumption{}, rolling{};
    float brakeTorque{}, grip{}, rainGrip{}, spring{}, shiftSeconds{};
    UpgradeTier brakeTier{}, tireTier{}, suspensionTier{}, aeroTier{}, engineTier{}, gearboxTier{};
    float rideOffset{}, brakeHeatCapacity=1.f;
    float nitrousCapacity{},superchargerBoostBar{};
};
enum class TuneFormat { Maps, Parts, Nitrous, Supercharger };
constexpr unsigned tunePartCount(TuneFormat format) {
    switch (format) {
    case TuneFormat::Maps: return 0u;
    case TuneFormat::Parts: return unsigned(UpgradePart::Nitrous);
    case TuneFormat::Nitrous: return unsigned(UpgradePart::Supercharger);
    case TuneFormat::Supercharger: return upgradePartCount;
    }
    return 0u;
}
inline constexpr float nitrousFlowKgPerSecond=.23f;
inline constexpr float nitrousTorqueBonus=.34f;
inline constexpr float superchargerTorquePerBar=.58f;
std::ostream& writeTune(std::ostream&,const Tune&,TuneFormat=TuneFormat::Supercharger);
bool readTune(std::istream&,Tune&,TuneFormat=TuneFormat::Supercharger);
Setup setupFor(const CarSpec&, Tune);
inline float tunedPeakTorque(const CarSpec& spec,const Setup& setup) {
    return setup.torque*(1.f+setup.superchargerBoostBar*superchargerTorquePerBar)/
           (1.f+spec.upgrades.superchargerBoostBar*superchargerTorquePerBar);
}
float tunedPowerKw(const CarSpec&,const Setup&);
float steeringFromStick(float);

struct Control {
    float throttle{}, brake{}, steer{}, handbrake{};
    bool reverse{};
    float overdrive{};
    bool digitalSteering{};
    bool holdAtRest{};
    bool reuseDistantPatch{}; // Ambient cars only, for one short suspension step.
};
struct Wheel {
    V3 mount{}, contact{}, normal{0,1,0};
    float springLength{}, compression{}, normalLoad{}, omega{}, angle{}, steer{}, slip{}, skid{};
    float slipRatio{},slipAngle{},gripUsed{},gripLimit{},brakePressure=1.f,temperature=.29f;
    float deflection{},hydroplaning{},soil{},rutRumble{};
    float groundSpeed{}, brakeTorque{}, parkingBrakeTorque{}, absRelease{};
    float brakeHeat{};
    SurfaceContact surface;
    bool grounded{};
    float contactBlend{};
    float longitudinalForce{}, lateralForce{}, lateralSpeed{}, longitudinalSlipSpeed{};
    float treadRiseK{}, rubberSmoke{}; // Local surface temperature rise and normalized emission rate.
};
struct TireFeedback {
    float braking{}, handbrake{}, cornering{}, wheelspin{};
};
// Use the actual signed patch forces and sliding velocities for road sound and rubber.
TireFeedback tireFeedback(const Wheel&, const CarSpec&, float servicePedal);
enum class CrashPart : uint8_t { Hood, Wing, FrontBumper, RearBumper, RearDeck, LeftMirror, RightMirror, LeftSkirt, RightSkirt,
    LeftHeadlight, RightHeadlight, LeftTaillight, RightTaillight, Windshield, LeftWindow, RightWindow, RearWindow,
    LeftFrontWheel, RightFrontWheel, LeftRearWheel, RightRearWheel, Count };
constexpr uint32_t crashPart(CrashPart panel) { return uint32_t{1}<<unsigned(panel); }
constexpr uint32_t classicCrashParts=crashPart(CrashPart::Hood)|crashPart(CrashPart::Wing);
constexpr uint32_t allCrashParts=crashPart(CrashPart::Count)-1u;
constexpr uint32_t wheelCrashParts=allCrashParts&~(crashPart(CrashPart::LeftFrontWheel)-1u);
struct PanelScar {
    V3 center{}, offset{}, travel{};
    float radius{}, abrasion{};
    // A paint groove records the actual contact span. Its sub-millimetre
    // offset retains the inward normal in the existing save layout.
    static constexpr float paintDepth=.00025f;
    static constexpr float tip=.020f;
    bool stroke() const { return abrasion>0.f && rf::dot(offset,offset)<=1.e-6f; }
    // Folding strength for the rendered mesh, derived from the saved dent depth.
    float visualCrush() const;
};
struct Damage {
    float condition() const;
    bool wrecked() const { return body>=.995f || engine>=.98f; }
    float body{}, engine{}, aero{}, alignment{};
    std::array<float,4> tires{};
    bool hoodLost{}, wingLost{};
    uint32_t detached{};
    std::array<PanelScar,8> scars{};
    uint8_t scarCount{};
    // The driving HUD reports structural and powertrain health. Keep the
    // broader condition() for servicing and tyre wear for its own gauge.
    float bodyEngineIntegrity() const {
        if (wrecked()) return 0.f;
        return rf::clamp(1.f-std::max(body,engine));
    }
    uint32_t missingParts() const {
        return detached | (hoodLost?crashPart(CrashPart::Hood):0u) | (wingLost?crashPart(CrashPart::Wing):0u);
    }
    bool missing(CrashPart panel) const { return (missingParts() & crashPart(panel))!=0; }
    unsigned addScar(PanelScar scar);
    // Strongest retained deformation around a mounting point in model coordinates.
    V3 dentAt(V3 point,float reach) const;
};
struct AeroFlow {
    float speed{}, forward = 1.f, vertical{};
    float frontRideDelta{}, rearRideDelta{};
    float spoilerDeployment{};
    float frontGround=1.f,rearGround=1.f;
};
struct AeroLoads {
    std::array<float,AeroPartCount> surfaces{};
    float front{}, rear{}, drag{};
    float downforce() const { return front+rear; }
};
V3 aeroCenter(const CarSpec&,AeroPart,float deployment);
float aeroIncidence(const CarSpec&,const Setup&,AeroPart,float deployment);
AeroLoads aerodynamicLoads(const CarSpec&, const Setup&, const Damage&, const AeroFlow&);

struct Impact {
    V3 point{}, normal{};
    float severity{};
    bool shedHood{}, shedWing{};
    uint32_t detached{};
    float scrape{};
    V3 tangent{};
};

struct ChassisContact {
    V3 point{}, normal{}, tangent{}, localPoint{};
    float speed{};
};

class Vehicle {
public:
    Vehicle(jsd::PhysicsWorld&, CarClass, Tune, Color livery, float liters);
    void place(jsd::PhysicsWorld&, const Track&, float s, float offset);
    void place(jsd::PhysicsWorld&, V3 ground, V3 forward);
    void restoreMotion(jsd::PhysicsWorld&,const jsd::BodyState&);
    // Seed suspension and the contact history before the first simulation step.
    void settleWheelContacts(const TerrainSurface&);
    void apply(jsd::PhysicsWorld&, const TerrainSurface&, const Control&, float dt,V3 wind={});
    Impact collide(const jsd::BodyState& before,V3 point,V3 inwardNormal,float normalSpeed,V3 tangentialVelocity={},
        std::optional<V3> localContact={});
    Impact scrape(V3 point,V3 inwardNormal,V3 tangent,float strength,std::optional<V3> localContact={});
    // Called at the physics cadence, independently of scrape sound and sparks.
    void traceScrape(V3 point,V3 inward,V3 relative,float strength,std::optional<V3> localContact,
                     uint32_t other,float dt);
    void endScrape() { stroke_={}; }
    void finishTick(jsd::PhysicsWorld& world) { previous = state; state = world.state(body); }
    void setAutomatic(bool);
    void applyTune(Tune);
    void shift(int direction);
    float longitudinalSpeed() const;
    float steerRange() const;
    float steeringLimit(float speedMps) const;
    float steeringBias() const; // Mean front toe offset in radians, including the speed-dependent limit.
    float integrity() const { return (1.f-damage.body)*100.f; }
    float condition() const;
    float engineDistress() const; // Normalized mechanical damage shared by drive and sound.
    float healthPower() const;
    float engineLoad() const; // Signed shaft torque normalized to the engine's peak torque.
    bool missingWheel(unsigned i) const {
        return damage.missing(static_cast<CrashPart>(unsigned(CrashPart::LeftFrontWheel)+i));
    }
    bool disabled() const { return fuel<=.001f || damage.wrecked(); }
    bool hasNitrous() const { return setup.nitrousCapacity>0.f; }
    float driveRatio() const;
    const CarSpec& spec() const { return carSpec(model); }
    V3 localWheel(unsigned wheel) const;
    Mat4 pose(float alpha) const;
    std::array<Wheel,4> interpolatedWheels(float alpha) const;
    std::array<Wheel,4> renderWheels(float alpha,const Mat4& chassis) const;

    CarClass model;
    Setup setup;
    BodyStyle bodyStyle;
    Color color;
    jsd::Body body;
    jsd::BodyState previous{}, state{};
    std::array<Wheel,4> wheels{};
    Damage damage;
    ChassisContact groundStrike,groundScrape;
    float fuel{}, rpm{}, throttle{}, brake{}, steering{}, impactFlash{};
    float wheelSlip{}, speed{}, shiftTimer{}, tireHeat{.27f};
    float downforce{}, spoilerDeployment{};
    float bodyDirt{}, bodyWetness{}, bottoming{};
    float sideslip{}, driftBlend{}, overdrive{}, stability{};
    float nitrousKg{}, nitrousFlow{}, superchargerPressureBar{};
    int gear{1};
    bool automatic{true};

private:
    void drivetrain(const Control&, float dt);
    float controlSteering(const Control&,V3 forward,V3 side,V3 up,float dt);
    void suspension(jsd::PhysicsWorld&,const TerrainSurface&,float yawCorrection,float dt,bool burnoutIntent,bool reusePatch);
    void aerodynamics(jsd::PhysicsWorld&, const Mat4&, V3 up, float dt,V3 wind);
    void underbody(jsd::PhysicsWorld&, const TerrainSurface&, const Mat4&, V3 up);
    std::array<float,2> rideDelta_{};
    std::array<Wheel,4> previousWheels_{};
    float wheelTick_{};
    float motorTorque_{},keySteering_{},parkingBrake_{};
    int pendingShift_{};
    bool spoilerRaised_{};
    bool parkingHold_{};
    bool chassisOnGround_{};
    // Transient only. A gap in contact or a teleport closes the stroke.
    struct ActiveStroke {
        V3 start{},last{},axis{},inward{};
        uint32_t other{};
        unsigned index=~0u;
    } stroke_;
    struct StraightCourse {
        V3 right{};
        float offset{},unloadedSeconds{};
    } course_;
};
}
