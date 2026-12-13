#pragma once

#include "vehicle.hpp"

namespace relay {

inline constexpr unsigned maximumRaceClass=20;
inline constexpr unsigned carClassUpgradeLimit=3;
inline constexpr unsigned ratingPointsPerClass=100;

struct CareerCarRating {
    unsigned score{};         // Includes fitted performance hardware and cosmetics.
    unsigned raceClass{};     // Performance hardware only.
    unsigned stockClass{};
    unsigned classLimit{};
};

// Derived from the saved model, hardware and finishes. Driving settings, damage and fuel do not affect a rating.
CareerCarRating careerCarRating(CarClass,const Tune& tune={},const BodyStyle& style={});

} // namespace relay
