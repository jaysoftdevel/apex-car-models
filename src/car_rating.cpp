#include "car_rating.hpp"

#include "paint_finishes.hpp"
#include "workshop.hpp"

#include <algorithm>
#include <cstddef>

namespace relay {
namespace {

// The first twenty entries are the minimum stock index for each class. The
// final entry fixes the scale above Class 20 while keeping the score finite.
constexpr std::array<float,maximumRaceClass+1u> stockThresholds{
    60.f,83.f,104.f,121.f,136.f,151.f,167.f,182.f,193.f,205.f,
    216.f,231.f,247.f,271.f,298.f,329.f,350.f,465.f,557.f,650.f,770.f
};

// Stages score the hardware's contribution over a whole race. Boost, gearing,
// brake fade and grip each score points even when peak engine power is unchanged.
constexpr std::array<std::array<unsigned,upgradeTiers.size()>,upgradePartCount> kitPoints{{
    {0,24,61,97}, // Engine
    {0,15,32,53}, // Transmission
    {0,12,29,47}, // Brakes
    {0,25,53,83}, // Tires
    {0,13,28,44}, // Suspension
    {0,16,33,55}, // Aero
    {0,13,23,34}, // Nitrous
    {0,27,52,81}  // Supercharger
}};

constexpr unsigned maxUpgradePoints=[] {
    unsigned total=0;
    for (const auto& points:kitPoints) total+=points.back();
    return total;
}();

unsigned stockScore(const CarSpec& spec) {
    // Power-to-weight sets the broad speed bands. Grip and brakes distinguish
    // factory chassis that have similar output for their weight.
    const float index=1000.f*spec.powerKw/spec.mass+33.f*(spec.grip-.89f)+2.5f*spec.brakeTorque/spec.mass;
    const auto upper=std::upper_bound(stockThresholds.begin(),stockThresholds.end()-1,index);
    const auto band=unsigned(std::max(std::ptrdiff_t{0},upper-stockThresholds.begin()-1));
    const float fraction=std::clamp((index-stockThresholds[band])/
        (stockThresholds[band+1u]-stockThresholds[band]),0.f,.999f);
    return band*ratingPointsPerClass+unsigned(fraction*float(ratingPointsPerClass));
}

unsigned cosmeticScore(const BodyStyle& style) {
    const auto color=paintBase(style.paint);
    unsigned score=color==factorySwatch || color==blackSwatch?0u:color;
    for (unsigned index=0;index<bodyPartCount;++index) {
        score+=std::min(bodyTierFor(BodyPart(index),style.options[index]),bodyOptionCount-1u);
        if (bodyPartCoatable(BodyPart(index)) && !style.carbon(BodyPart(index)))
            score+=std::min(unsigned(style.finishes[index]),bodyFinishCount-1u);
    }
    return score;
}

} // namespace

CareerCarRating careerCarRating(CarClass model,const Tune& tune,const BodyStyle& style) {
    const auto factory=stockScore(carSpec(model));
    const auto stockClass=1u+factory/ratingPointsPerClass;
    const auto limit=std::min(maximumRaceClass,stockClass+carClassUpgradeLimit);
    unsigned performance=factory;
    for (unsigned index=0;index<upgradePartCount;++index) {
        const auto tier=tune.parts[index];
        if (tier!=UpgradeTier::Factory && !workshopKit(model,UpgradePart(index),tier).name.empty())
            performance+=kitPoints[index][unsigned(tier)];
    }
    return {performance+cosmeticScore(style),std::min(limit,1u+performance/ratingPointsPerClass),stockClass,limit,performance};
}

const std::array<CarClass,playableCars.size()>& carsByPerformance() {
    static const auto ordered=[] {
        auto models=playableCars;
        std::ranges::sort(models,[](CarClass a,CarClass b) {
            const auto& first=carSpec(a);
            const auto& second=carSpec(b);
            const auto ratingA=stockScore(first),ratingB=stockScore(second);
            if (ratingA!=ratingB) return ratingA<ratingB;
            const float powerA=first.powerKw/first.mass,powerB=second.powerKw/second.mass;
            return powerA==powerB?a<b:powerA<powerB;
        });
        return models;
    }();
    return ordered;
}

std::optional<Tune> tuneForRaceClass(CarClass model,const CareerCarRating& target) {
    const auto factory=careerCarRating(model);
    if (target.raceClass<factory.stockClass || target.raceClass>factory.classLimit) return {};
    if (factory.raceClass==target.raceClass && factory.score>=target.score) return Tune{};

    // Keep one legal setup per reachable point total. Each pass fits at most one kit to that part.
    std::array<std::optional<Tune>,maxUpgradePoints+1u> setups{};
    setups.front().emplace();
    for (unsigned part=0;part<upgradePartCount;++part) {
        const auto previous=setups;
        for (unsigned stage=1;stage<upgradeTiers.size();++stage) {
            const auto tier=UpgradeTier(stage);
            if (workshopKit(model,UpgradePart(part),tier).name.empty()) continue;
            const unsigned points=kitPoints[part][stage];
            for (unsigned sum=0;sum+points<setups.size();++sum) {
                if (!previous[sum] || setups[sum+points]) continue;
                auto tune=*previous[sum];
                tune.parts[part]=tier;
                setups[sum+points]=tune;
            }
        }
    }

    std::optional<Tune> best;
    unsigned closest=~0u;
    for (unsigned points=0;points<setups.size();++points) {
        const unsigned score=factory.score+points;
        if (!setups[points] || std::min(factory.classLimit,1u+score/ratingPointsPerClass)!=target.raceClass)
            continue;
        const unsigned gap=std::max(score,target.score)-std::min(score,target.score);
        if (gap>=closest) continue;
        best=setups[points];
        closest=gap;
        if (gap==0u) break;
    }
    return best;
}

} // namespace relay
