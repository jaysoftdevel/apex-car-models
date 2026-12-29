#pragma once

#include "workshop.hpp"
#include <iosfwd>

namespace relay {
struct PaintResponse {
    float metallic, roughness, coat, coatRoughness;
};

struct PaintFinish {
    std::string_view name;
    Color color;
    unsigned price;
    PaintResponse optics;
};
inline constexpr std::array paintFinishes{
    PaintFinish{"Factory paint",{},0,{.21f,.31f,.90f,.17f}},
    PaintFinish{"Graphite",{.09f,.118f,.15f,1.f},380,{.38f,.31f,.92f,.167f}},
    PaintFinish{"Pearl white",{.82f,.86f,.91f,1.f},860,{.15f,.34f,.93f,.170f}},
    PaintFinish{"Laguna blue",{.026f,.22f,.49f,1.f},740,{.24f,.30f,.93f,.151f}},
    PaintFinish{"British green",{.033f,.195f,.105f,1.f},740,{.075f,.33f,.92f,.176f}},
    PaintFinish{"Candy cherry",{.57f,.033f,.070f,1.f},980,{.23f,.30f,.97f,.130f}},
    PaintFinish{"Brushed silver",{.60f,.65f,.72f,1.f},840,{.47f,.37f,.84f,.212f}},
    PaintFinish{"Copper sunset",{.68f,.27f,.080f,1.f},980,{.35f,.31f,.94f,.151f}},
    PaintFinish{"Midnight violet",{.18f,.077f,.29f,1.f},890,{.31f,.31f,.93f,.159f}}
};

// IDs 0..8 retain their original price and optics in existing garages. The
// high part of this byte selects the coating independently of the colour.
// Keep the stride fixed even if more finishes are added in future.
enum class Coating : unsigned { Original, Gloss, Metallic, Pearl, Matte, Satin, Shift };
struct PaintMode {
    std::string_view name;
    PaintResponse optics;
    unsigned premium;
};
inline constexpr std::array paintModes{
    PaintMode{"Original",{},0},
    PaintMode{"Solid gloss",{.025f,.275f,.98f,.122f},160},
    PaintMode{"Metallic",{.72f,.295f,.91f,.165f},350},
    PaintMode{"Pearlescent",{.22f,.26f,.96f,.145f},540},
    PaintMode{"Matte",{.025f,.79f,.045f,.64f},220},
    PaintMode{"Satin",{.115f,.505f,.34f,.38f},260},
    PaintMode{"Color shift",{.46f,.235f,.96f,.126f},720}
};
inline constexpr unsigned paintStride=9;
inline constexpr unsigned paintCount=paintStride*unsigned(paintModes.size());
static_assert(paintFinishes.size()==paintStride && paintCount<=256u);
inline constexpr bool validPaint(unsigned code) { return code<paintCount; }
inline constexpr unsigned paintBase(unsigned code) { return validPaint(code)?code%paintStride:0u; }
inline constexpr unsigned paintMode(unsigned code) { return validPaint(code)?code/paintStride:0u; }
inline constexpr unsigned selectPaint(unsigned color,unsigned mode) {
    return color<paintStride && mode<paintModes.size()?color+paintStride*mode:0u;
}
inline constexpr unsigned paintPrice(unsigned code) {
    return paintFinishes[paintBase(code)].price+paintModes[paintMode(code)].premium;
}
inline constexpr unsigned paintUnlockLevel(unsigned finish) {
    constexpr std::array<unsigned,paintFinishes.size()> levels{1,1,7,3,4,15,12,17,14};
    return validPaint(finish)?levels[paintBase(finish)]:21u;
}

inline Color paintColor(unsigned finish,Color factory) {
    return paintBase(finish)?paintFinishes[paintBase(finish)].color:factory;
}

inline PaintResponse factoryPaintResponse(float metallic,float roughness,float coat,float coatRoughness) {
    // Keep the authored difference between solid and metallic paint. The clear
    // resin supplies the sharp highlight, while the pigmented base scatters it.
    // Older exports have no coating extension. Calibrate them to the same resin
    // as the new bodies, keeping metallic pigments and weathering independent.
    const float gloss=coat>0.f && coatRoughness>0.f ? coatRoughness : .155f;
    return {.035f+.64f*rf::clamp(metallic),rf::clamp(roughness+.045f,.245f,.365f),
        rf::clamp(coat,.90f,.98f),rf::clamp(gloss,.145f,.183f)};
}

inline PaintResponse paintResponse(unsigned finish,PaintResponse factory) {
    if (paintMode(finish)) return paintModes[paintMode(finish)].optics;
    return paintBase(finish)?paintFinishes[paintBase(finish)].optics:factory;
}

inline BodyKit paintQuote(unsigned code) {
    return {paintFinishes[paintBase(code)].name,{},paintUnlockLevel(code),paintPrice(code)};
}

// A part uses its supplier's material at zero. The remaining choices are the
// paint studio finishes in order, starting with the chassis's factory paint.
inline constexpr unsigned bodyFinishCount=static_cast<unsigned>(paintFinishes.size())+1u;
inline Color partFinishColor(unsigned selection,Color factory) {
    return selection?paintColor(selection-1u,factory):factory;
}
inline PaintResponse partFinishResponse(unsigned selection,PaintResponse factory) {
    return selection?paintResponse(selection-1u,factory):factory;
}
std::ostream& writePartFinishes(std::ostream&,const BodyStyle&);
bool readPartFinishes(std::istream&,BodyStyle&);
}
