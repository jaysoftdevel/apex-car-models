#include "workshop.hpp"
#include <algorithm>

namespace relay {
namespace {
constexpr std::array<unsigned,carCount> carPrices{33000,150000,79000,164000,3900000,67000};
float fitCost(unsigned value) {
    if (value<18000) return .86f;
    if (value<48000) return 1.f;
    if (value<90000) return 1.12f;
    if (value<160000) return 1.30f;
    if (value<250000) return 1.45f;
    if (value<600000) return 1.84f;
    return 3.15f;
}
unsigned shopDollars(float price) { return unsigned(std::lround(price*.1f))*10u; }

using Kits=std::array<WorkshopKit,3>;

constexpr Kits engine{{
    {"Road induction and ECU","Fits a sealed intake and remaps fueling and ignition for a small torque gain."},
    {"High-flow road package","Pairs intake and exhaust hardware with a full-load calibration."},
    {"Balanced competition engine","Fits reinforced internals and revised valve gear for sustained race output."}}};
constexpr Kits turboEngine{{
    {"Charge-pipe and ECU kit","Seals the charge tract and recalibrates the factory turbo's boost control."},
    {"Uprated charge cooler","A larger intercooler and revised load map sustain charge density under boost."},
    {"Competition turbo package","A high-flow turbo and strengthened internals raise sustained engine output."}}};
constexpr Kits rotaryEngine{{
    {"Rotary induction kit","A freer intake and revised fueling improve rotor filling."},
    {"Street port package","Reprofiled intake ports and a tuned exhaust improve breathing at speed."},
    {"Competition rotary package","Race porting, reinforced apex seals and extra oil cooling support sustained high rpm."}}};
constexpr Kits transmission{{
    {"Short-throw linkage","A refreshed linkage and shorter final drive sharpen road shifts."},
    {"Sport final-drive package","A shorter final drive, new mounts and upgraded synchros speed up shifts."},
    {"Competition close ratios","A track final drive and strengthened shift hardware cut time between gears."}}};
constexpr Kits roadAero{{
    {"Model-fit front lip","Extends the original lower air dam."},
    {"Floor-edge fences","Reduces air leakage under the sills."},
    {"Splitter and rear extraction","A deeper front lip and more rear floor extraction."}
}};
constexpr Kits trackAero{{
    {"Splitter and flap trim","More leading-edge load and a rear flap trim change."},
    {"Wing and floor kit","Extends the aero chord and seals the floor."},
    {"High-downforce package","Greater foil incidence and more rear extraction."}
}};
constexpr std::array<std::array<unsigned,3>,upgradePartCount> performanceLevels{{
    {3,8,16}, {2,7,15}, {1,6,12}, {1,5,11}, {1,7,14}, {4,10,18}, {6,10,17}, {9,13,20}
}};
using BodyKits=std::array<BodyKit,bodyOptionCount>;
constexpr BodyKit factoryBody{"Factory finish","Restore the original finish for this part.",1,0};
constexpr std::array<BodyKits,5> legacyFinishes{{
    {{factoryBody,
        {"Graphite powder coat","A durable satin finish for the existing wheel hubs and spokes.",1,240},
        {"Brushed silver alloy","A brushed face and clear protective coat on the original rims.",6,580},
        {"Bronze ceramic finish","A heat-resistant bronze coating with a satin sheen.",14,1250}}},
    {{factoryBody,
        {"Light smoke film","A light neutral tint for the side and rear glass.",2,220},
        {"Ceramic side film","A darker, blue-grey finish for the side and rear panes.",8,460},
        {"Rear privacy package","Keeps a lighter front side pane and adds deeper rear smoke.",16,720}}},
    {{factoryBody,
        {"Satin hood wrap","The factory hood inset gains a satin graphite finish.",4,310},
        {"Contrast hood wrap","A gloss charcoal film accents the original hood contours.",11,670},
        {"Graphite competition finish","A low-glare textured finish on the factory hood inset.",17,1100}}},
    {{factoryBody,
        {"Textured bumper protector","A dark scuff-resistant finish for the original front panel.",5,340},
        {"Satin front accent","A satin clear finish on the factory front panel contours.",12,680},
        {"Front show glaze","A deep gloss finish with refined highlights on the front panel.",18,1080}}},
    {{factoryBody,
        {"Textured rear protector","A dark scuff-resistant finish for the original rear panel.",5,340},
        {"Satin rear accent","A satin clear finish on the factory rear panel contours.",13,680},
        {"Rear show glaze","A deep gloss finish with refined highlights on the rear panel.",19,1080}}}
}};
}

std::string dollars(uint64_t amount) {
    auto result=std::to_string(amount);
    for (int before=int(result.size())-3;before>0;before-=3) result.insert(unsigned(before),1,',');
    result.insert(result.begin(),'$');
    return result;
}
unsigned workshopPrice(CarClass model,UpgradePart part,UpgradeTier tier) {
    if (tier==UpgradeTier::Factory || workshopKit(model,part,tier).name.empty()) return 0;
    constexpr std::array<std::array<unsigned,3>,upgradePartCount> prices{{
        {520,1580,6100}, {380,2450,5680}, {390,2190,6180}, {420,890,1480},
        {410,1520,3740}, {410,1390,3650}, {540,990,1790}, {3180,4850,8180}
    }};
    const bool consumable=part==UpgradePart::Tires || part==UpgradePart::Nitrous;
    const unsigned carValue=model==careerStarterCar?3900u:
        importedCar(model)?importedCarPrice(model):carPrices[unsigned(model)];
    const float factor=1.f+(fitCost(carValue)-1.f)*(consumable?.62f:1.f);
    return shopDollars(float(prices[unsigned(part)][unsigned(tier)-1])*factor);
}

unsigned workshopUnlockLevel(UpgradePart part,UpgradeTier tier) {
    if (unsigned(part)>=upgradePartCount || unsigned(tier)>=upgradeTiers.size()) return 21;
    return tier==UpgradeTier::Factory?1u:performanceLevels[unsigned(part)][unsigned(tier)-1u];
}

WorkshopKit workshopKit(CarClass model,UpgradePart part,UpgradeTier tier) {
    if (unsigned(part)>=upgradePartCount || unsigned(tier)>=upgradeTiers.size()) return {};
    const auto& spec=carSpec(model);
    if (spec.electric) {
        if (part==UpgradePart::Nitrous || part==UpgradePart::Supercharger) return {};
        if (tier!=UpgradeTier::Factory) {
            const auto stage=unsigned(tier)-1u;
            constexpr Kits inverters{{{"Motor calibration","Revised motor output and inverter limits."},
                {"Performance inverter","Raised drive current with improved cooling."},
                {"Competition inverter","Track motor calibration and thermal headroom."}}};
            constexpr Kits reduction{{{"Road reduction gear","Shorter single-speed final drive."},
                {"Sport reduction gear","Closer final drive for short tracks."},
                {"Race reduction gear","Shortest ratio for corner exits."}}};
            if (part==UpgradePart::Engine) return inverters[stage];
            if (part==UpgradePart::Transmission) return reduction[stage];
        }
    }
    if (part==UpgradePart::Nitrous) {
        constexpr std::array<WorkshopKit,4> bottles{{
            {"Original equipment","Drive with the original intake and fuel system."},
            {"Compact wet nitrous kit","A 0.90 kg bottle with a compact road kit and separate fuel feed."},
            {"Wet nitrous kit","A 2.30 kg bottle provides a longer on-demand boost."},
            {"Endurance wet nitrous kit","A 3.80 kg bottle extends full-boost time without changing jet output."}
        }};
        return bottles[unsigned(tier)];
    }
    if (part==UpgradePart::Supercharger) {
        if (spec.stats && spec.upgrades.superchargerBoostBar>0.f)
            return tier==UpgradeTier::Factory?WorkshopKit{"Factory supercharger","The car's rated power includes the installed belt-driven compressor."}:WorkshopKit{};
        if (spec.upgrades.superchargerBoostBar>0.f)
            return tier==UpgradeTier::Factory?WorkshopKit{"Factory twin-screw","Belt-driven and charge-cooled from the factory."}:WorkshopKit{};
        constexpr std::array<WorkshopKit,4> chargers{{
            {"Factory induction","Restore the original intake and boost hardware."},
            {"Low-boost centrifugal kit","A conservative pulley and bypass valve add modest charge pressure."},
            {"Belt-driven supercharger","An intercooled compressor, bypass valve and revised fueling raise torque."},
            {"Competition charge package","A high-flow compressor, improved cooling and larger injectors support more boost."}
        }};
        return chargers[unsigned(tier)];
    }
    if (tier==UpgradeTier::Factory) return {"Original equipment","Restore the original hardware for this car."};
    const auto stage=unsigned(tier)-1;
    constexpr Kits brakes{{{"Road pads and fresh fluid","A cold-capable pad compound and fresh fluid improve initial braking."},
        {"Two-piece rotor kit","Vented floating rotors and fixed calipers give higher torque and heat capacity."},
        {"Endurance brakes","Larger iron rotors and endurance pads sustain repeated braking."}}};
    constexpr Kits tires{{{"Wet sport compound","Wet-road compound."},
        {"Track-day semi-slicks","Dry-grip compound."},
        {"Competition slicks","Maximum dry grip."}}};
    constexpr Kits dampers{{{"Matched road springs","A moderate drop and firmer rates keep some compliance on rough roads."},
        {"Sport coilovers","A lower ride height and firmer rates reduce body movement."},
        {"Competition spring package","Shorter track springs offer the firmest rates and smallest floor clearance."}}};
    switch (part) {
    case UpgradePart::Engine:
        if (spec.stats && spec.stats->rotors>0) return rotaryEngine[stage];
        return (spec.turbo?turboEngine:engine)[stage];
    case UpgradePart::Transmission: return transmission[stage];
    case UpgradePart::Brakes: return brakes[stage];
    case UpgradePart::Tires: return tires[stage];
    case UpgradePart::Suspension: return dampers[stage];
    case UpgradePart::Aero: return model==CarClass::SolsticeR?trackAero[stage]:roadAero[stage];
    default: return {};
    }
}

bool WorkshopProgress::has(UpgradePart part,UpgradeTier tier) const {
    return unsigned(part)<upgradePartCount && unsigned(tier)<upgradeTiers.size() &&
        (owned[unsigned(part)]&(1u<<unsigned(tier)))!=0;
}
bool WorkshopProgress::shows(CarClass model,UpgradePart part,UpgradeTier tier) const {
    return has(part,tier) || !workshopKit(model,part,tier).name.empty();
}
UpgradeTier WorkshopProgress::prerequisite(CarClass model,UpgradePart part,UpgradeTier tier) const {
    // The small and medium boost kits are standalone fitments. Racing kits build on the medium hardware.
    if ((part==UpgradePart::Nitrous || part==UpgradePart::Supercharger) && tier!=UpgradeTier::Racing)
        return UpgradeTier::Factory;
    for (unsigned i=unsigned(tier);i>1;--i) {
        const auto candidate=static_cast<UpgradeTier>(i-1);
        if (!workshopKit(model,part,candidate).name.empty()) return candidate;
    }
    return UpgradeTier::Factory;
}
bool WorkshopProgress::canApply(CarClass model,UpgradePart part,UpgradeTier tier,unsigned level) const {
    if (unsigned(part)>=upgradePartCount || unsigned(tier)>=upgradeTiers.size()) return false;
    const auto& spec=carSpec(model);
    if ((part==UpgradePart::Nitrous && spec.electric) ||
        (part==UpgradePart::Supercharger && (spec.electric || spec.upgrades.superchargerBoostBar>0.f)))
        return tier==UpgradeTier::Factory;
    return has(part,tier) || (level>=workshopUnlockLevel(part,tier) && shows(model,part,tier) &&
        has(part,prerequisite(model,part,tier)));
}
bool WorkshopProgress::apply(CarClass model,Tune& tune,UpgradePart part,UpgradeTier tier,unsigned level) {
    if (!canApply(model,part,tier,level)) return false;
    tune.parts[unsigned(part)]=tier;
    owned[unsigned(part)]|=1u<<unsigned(tier);
    return true;
}
void WorkshopProgress::includeInstalled(CarClass model,const Tune& tune) {
    for (unsigned i=0;i<upgradePartCount;++i) {
        const auto part=static_cast<UpgradePart>(i);
        auto installed=tune.parts[i];
        owned[i]|=1u<<unsigned(installed);
        while (installed!=UpgradeTier::Factory) {
            installed=prerequisite(model,part,installed);
            owned[i]|=1u<<unsigned(installed);
        }
    }
}

std::string_view bodyPartName(BodyPart part) {
    switch (part) {
    case BodyPart::Rims: return "Wheel finish";
    case BodyPart::Tint: return "Window film";
    case BodyPart::Hood: return "Hood";
    case BodyPart::FrontBumper: return "Front bumper";
    case BodyPart::RearBumper: return "Rear bumper";
    case BodyPart::Skirts: return "Side skirts";
    case BodyPart::Wing: return "Rear wing";
    case BodyPart::Flares: return "Wheel arches";
    default: return {};
    }
}

BodyKit originalBodyFinish(BodyPart part,unsigned option) {
    const auto category=std::ranges::find(bodyKitParts,part);
    const auto index=std::size_t(category-bodyKitParts.begin());
    return index<legacyFinishes.size() && option<bodyOptionCount ?
        legacyFinishes[index][option]:BodyKit{};
}

BodyKit bodyKit(BodyPart part,unsigned option) {
    if (part==BodyPart::Rims || part==BodyPart::Tint) return originalBodyFinish(part,option);
    const auto found=std::ranges::find(bodyAeroParts,part);
    if (found==bodyAeroParts.end() || option>=bodyOptionsFor(part)) return {};
    if (!option) return {"Factory","Restore this area to its standard shape.",1,0};
    constexpr std::array<std::array<BodyKit,3>,bodyAeroParts.size()> parts{{
        {{{"Street","A contoured chin spoiler follows the lower bumper.",5,340},
          {"Sport","A low splitter extends the leading edge.",12,680},
          {"Circuit","A deep splitter adds vertical fences at the corners.",18,1080}}},
        {{{"Street","A shaped rear valance extends the bumper downwards.",5,340},
          {"Sport","Raised strakes divide the lower diffuser.",13,680},
          {"Circuit","A deep diffuser divides airflow into channels.",19,1080}}},
        {{{"Street","Shaped extensions follow both sills.",2,280},
          {"Sport","Broad blades run between the wheel arches.",7,610},
          {"Circuit","Raised end fins frame both sill blades.",14,1070}}},
        {{{"Street","A low swept lip finishes the rear edge.",3,390},
          {"Sport","A single raised aerofoil spans the tail.",9,940},
          {"Circuit","Two stacked wing elements sit above the tail.",16,1860}}},
        {{{"Street","A contoured hood follows the front body lines.",4,310},
          {"Sport","A sculpted closed hood follows the front fenders.",11,670},
          {"Circuit","A raised center section shapes the closed hood.",17,1100}}},
        {{{"Street","Slim extensions trace all four wheel openings.",2,320},
          {"Sport","Wider arch lips accent the wheel shoulders.",8,735},
          {"Circuit","Wide arches with exposed fasteners at each wheel.",15,1430}}}
    }};
    if (option>=4u) {
        constexpr std::array<BodyKit,3> intakes{{
            {"Street intake","A raised intake sits on the contoured hood.",4,420},
            {"Sport intake","A ducted opening accents the sport hood.",11,850},
            {"Circuit intake","A deep air inlet with competition trim.",17,1380}}};
        return intakes[option-4u];
    }
    return parts[std::size_t(found-bodyAeroParts.begin())][option-1u];
}

unsigned bodyUpgradeUnlockLevel(BodyPart part,unsigned option) {
    const auto kit=bodyKit(part,option);
    return kit.name.empty()?21u:kit.level;
}

bool BodyProgress::has(BodyPart part,unsigned option) const {
    return unsigned(part)<bodyPartCount && option<bodyOptionsFor(part) && (owned[unsigned(part)]&(1u<<option))!=0;
}

bool BodyProgress::canApply(BodyPart part,unsigned option,unsigned level) const {
    return !bodyKit(part,option).name.empty() && (has(part,option) || level>=bodyUpgradeUnlockLevel(part,option));
}

bool BodyProgress::apply(BodyPart part,unsigned option,unsigned level) {
    if (!canApply(part,option,level)) return false;
    installed.options[unsigned(part)]=static_cast<unsigned char>(option);
    if (!option) installed.finishes[unsigned(part)]=0;
    owned[unsigned(part)]|=static_cast<unsigned char>(1u<<option);
    return true;
}
}
