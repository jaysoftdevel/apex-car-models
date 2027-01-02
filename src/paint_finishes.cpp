#include "paint_finishes.hpp"

#include <istream>
#include <ostream>

namespace relay {
static_assert(carbonFinishCode==bodyFinishCount);
std::ostream& writePartFinishes(std::ostream& out,const BodyStyle& style) {
    for (unsigned index=0;index<bodyPartCount;++index) {
        const auto part=static_cast<BodyPart>(index);
        out<<' '<<(style[part] && bodyPartCoatable(part)?style.finish(part):0u);
    }
    return out;
}

bool readPartFinishes(std::istream& in,BodyStyle& style) {
    auto finishes=style.finishes;
    for (unsigned index=0;index<finishes.size();++index) {
        const auto part=static_cast<BodyPart>(index);
        unsigned value{};
        if (!(in>>value) || (value>=bodyFinishCount && !(value==carbonFinishCode && carbonEligible(part))) ||
            (value && (!style[part] || !bodyPartCoatable(part))))
            return false;
        finishes[index]=static_cast<unsigned char>(value);
    }
    style.finishes=finishes;
    return true;
}
}
