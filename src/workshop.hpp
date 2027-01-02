#pragma once

#include "vehicle.hpp"
#include <optional>
#include <string>

namespace relay {
struct WorkshopKit {
    std::string_view name, description;
};

WorkshopKit workshopKit(CarClass,UpgradePart,UpgradeTier);
unsigned workshopPrice(CarClass,UpgradePart,UpgradeTier);
unsigned workshopUnlockLevel(UpgradePart,UpgradeTier);
std::string dollars(uint64_t amount);

struct BodyKit {
    std::string_view name,description;
    unsigned level{},price{};
};
enum class BodyMaterial : unsigned { BodyColor, Carbon, Mixed };
inline constexpr std::array bodyAeroParts{BodyPart::FrontBumper,BodyPart::RearBumper,
    BodyPart::Skirts,BodyPart::Wing,BodyPart::Hood,BodyPart::Flares};
inline constexpr std::array bodyKitParts{BodyPart::Rims,BodyPart::Tint,BodyPart::Hood,
    BodyPart::FrontBumper,BodyPart::RearBumper,BodyPart::Skirts,BodyPart::Wing,BodyPart::Flares};

// Full kits are recipes over six independent slots. Changing one part
// immediately breaks the match. Paint, wheel finish and tint stay intact.
constexpr unsigned bodyKitChoice(BodyPart part,unsigned kit) {
    return part==BodyPart::Hood && kit>=2u?kit+3u:kit;
}
inline constexpr unsigned customBodyKit=4u;
inline unsigned installedBodyKit(const BodyStyle& look) {
    const auto kit=look[BodyPart::FrontBumper];
    for (auto part:bodyAeroParts)
        if (look[part]!=bodyKitChoice(part,kit)) return customBodyKit;
    return kit;
}
BodyKit originalBodyFinish(BodyPart,unsigned option);
std::string_view bodyPartName(BodyPart);
BodyKit bodyKit(BodyPart,unsigned option);
unsigned bodyUpgradeUnlockLevel(BodyPart,unsigned option);

struct BodyProgress {
    BodyStyle installed;
    std::array<unsigned char,bodyPartCount> owned{};
    BodyProgress() { owned.fill(1); }
    bool has(BodyPart,unsigned option) const;
    bool canApply(BodyPart,unsigned option,unsigned level) const;
    bool apply(BodyPart,unsigned option,unsigned level);
    void retainPaint() { installed.retainPaint(); owned.fill(1); }
    bool operator==(const BodyProgress&) const=default;
};

struct WorkshopProgress {
    std::array<unsigned,upgradePartCount> owned=[] {
        std::array<unsigned,upgradePartCount> masks;
        masks.fill(1);
        return masks;
    }();
    bool has(UpgradePart,UpgradeTier) const;
    bool shows(CarClass,UpgradePart,UpgradeTier) const;
    UpgradeTier prerequisite(CarClass,UpgradePart,UpgradeTier) const;
    bool canApply(CarClass,UpgradePart,UpgradeTier,unsigned level=20) const;
    bool apply(CarClass,Tune&,UpgradePart,UpgradeTier,unsigned level=20);
    void includeInstalled(CarClass,const Tune&);
};
}
