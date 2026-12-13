#include "workshop.hpp"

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
    {"Revised inlet","Improves charge delivery."},
    {"Uprated charge cooler","Supports sustained load."},
    {"Competition engine","Raises peak output."}}};
constexpr Kits transmission{{
    {"Track final drive","Improves response at corner exit."},
    {"Sport gear stack","Shortens shift times."},
    {"Competition gearbox","Quicker gear changes."}}};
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
constexpr Kits roofAero{{
    {"Front lip and roof flap","Adds a front lip and a trailing flap at the hatch."},
    {"Hatch floor-edge kit","Extends the splitter and seals the floor edges."},
    {"Hatch diffuser package","Deepens the extraction strakes under the rear bumper."}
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
        {520,1580,6100}, {380,2450,5680}, {690,2190,6180}, {520,890,1480},
        {410,1520,3740}, {410,1390,3650}, {0,990,0}, {0,4850,0}
    }};
    const bool consumable=part==UpgradePart::Tires || part==UpgradePart::Nitrous;
    const float factor=1.f+(fitCost(importedCar(model)?importedCarPrice(model):carPrices[unsigned(model)])-1.f)*(consumable?.62f:1.f);
    return shopDollars(float(prices[unsigned(part)][unsigned(tier)-1])*factor);
}

WorkshopKit workshopKit(CarClass model,UpgradePart part,UpgradeTier tier) {
    if (carSpec(model).electric) {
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
        if (tier==UpgradeTier::Factory) return {"Original equipment","Drive with the standard engine."};
        if (tier==UpgradeTier::Performance) return {"Wet nitrous kit","2.30 kg bottle with an on-demand boost."};
        return {};
    }
    if (part==UpgradePart::Supercharger) {
        if (carSpec(model).upgrades.superchargerBoostBar>0.f)
            return tier==UpgradeTier::Factory?WorkshopKit{"Factory twin-screw","Belt-driven and charge-cooled from the factory."}:WorkshopKit{};
        if (tier==UpgradeTier::Factory) return {"Factory induction","Restore the original intake and boost hardware."};
        if (tier==UpgradeTier::Performance) return {"Belt-driven supercharger","Intercooled compressor with a bypass valve and revised fueling."};
        return {};
    }
    if (tier==UpgradeTier::Factory) return {"Original equipment","Restore the original hardware for this car."};
    const auto stage=unsigned(tier)-1;
    constexpr Kits brakes{{{"Vented steel discs","Vented iron rings and revised pads."},
        {"Floating disc kit","Two-piece rotors and fixed calipers."},
        {"Endurance iron rotors","Raised thermal capacity."}}};
    constexpr Kits tires{{{"Wet sport compound","Wet-road compound."},
        {"Track-day semi-slicks","Dry-grip compound."},
        {"Competition slicks","Maximum dry grip."}}};
    constexpr Kits dampers{{{"Sport spring set","Shorter springs."},
        {"Adjustable coilovers","Adjustable damping."},
        {"Competition dampers","Track spring rates."}}};
    switch (part) {
    case UpgradePart::Engine: return engine[stage];
    case UpgradePart::Transmission: return transmission[stage];
    case UpgradePart::Brakes: return brakes[stage];
    case UpgradePart::Tires: return tires[stage];
    case UpgradePart::Suspension: return dampers[stage];
    case UpgradePart::Aero: return model==CarClass::FoundryGt?trackAero[stage]:roadAero[stage];
    default: return {};
    }
}

bool WorkshopProgress::has(UpgradePart part,UpgradeTier tier) const {
    return (owned[unsigned(part)]&(1u<<unsigned(tier)))!=0;
}
bool WorkshopProgress::shows(CarClass model,UpgradePart part,UpgradeTier tier) const {
    return has(part,tier) || !workshopKit(model,part,tier).name.empty();
}
UpgradeTier WorkshopProgress::prerequisite(CarClass model,UpgradePart part,UpgradeTier tier) const {
    for (unsigned i=unsigned(tier);i>1;--i) {
        const auto candidate=static_cast<UpgradeTier>(i-1);
        if (!workshopKit(model,part,candidate).name.empty()) return candidate;
    }
    return UpgradeTier::Factory;
}
bool WorkshopProgress::canApply(CarClass model,UpgradePart part,UpgradeTier tier) const {
    const auto& spec=carSpec(model);
    if ((part==UpgradePart::Nitrous && spec.electric) ||
        (part==UpgradePart::Supercharger && (spec.electric || spec.upgrades.superchargerBoostBar>0.f)))
        return tier==UpgradeTier::Factory;
    return has(part,tier) || (shows(model,part,tier) && has(part,prerequisite(model,part,tier)));
}
bool WorkshopProgress::apply(CarClass model,Tune& tune,UpgradePart part,UpgradeTier tier) {
    if (!canApply(model,part,tier)) return false;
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
}
