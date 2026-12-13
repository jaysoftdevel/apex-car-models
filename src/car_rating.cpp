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
    unsigned score=std::min(unsigned(style.paint),unsigned(paintFinishes.size()-1u));
    for (unsigned index=0;index<bodyPartCount;++index) {
        score+=std::min(unsigned(style.options[index]),bodyOptionCount-1u);
        if (bodyPartCoatable(BodyPart(index)))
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
    return {performance+cosmeticScore(style),std::min(limit,1u+performance/ratingPointsPerClass),stockClass,limit};
}

} // namespace relay
