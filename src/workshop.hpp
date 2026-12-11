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
std::string dollars(uint64_t amount);

struct BodyProgress {
    BodyStyle installed;
    std::array<unsigned char,bodyPartCount> owned{};
    BodyProgress() { owned.fill(1); }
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
    bool canApply(CarClass,UpgradePart,UpgradeTier) const;
    bool apply(CarClass,Tune&,UpgradePart,UpgradeTier);
    void includeInstalled(CarClass,const Tune&);
};
}
