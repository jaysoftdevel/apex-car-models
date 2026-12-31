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
    PaintFinish{"Default",jetBlack,0,{.21f,.31f,.90f,.17f}},
    PaintFinish{"Graphite",{.09f,.118f,.15f,1.f},380,{.38f,.31f,.92f,.167f}},
    PaintFinish{"Pearl white",{.82f,.86f,.91f,1.f},860,{.15f,.34f,.93f,.170f}},
    PaintFinish{"Laguna blue",{.026f,.22f,.49f,1.f},740,{.24f,.30f,.93f,.151f}},
    PaintFinish{"British green",{.033f,.195f,.105f,1.f},740,{.075f,.33f,.92f,.176f}},
    PaintFinish{"Candy cherry",{.57f,.033f,.070f,1.f},980,{.23f,.30f,.97f,.130f}},
    PaintFinish{"Brushed silver",{.60f,.65f,.72f,1.f},840,{.47f,.37f,.84f,.212f}},
    PaintFinish{"Copper sunset",{.68f,.27f,.080f,1.f},980,{.35f,.31f,.94f,.151f}},
    PaintFinish{"Midnight violet",{.18f,.077f,.29f,1.f},890,{.31f,.31f,.93f,.159f}},
    PaintFinish{"Factory paint",{},0,{.21f,.31f,.90f,.17f}},
    PaintFinish{"Jet black",jetBlack,0,{.045f,.195f,1.f,.098f}}
};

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
// Paint is one saved byte. Zero follows the model's JSON. Preserve 1..62
// (presets and coated factory), 63 (factory) and 64..69 (coated black).
// Append uncoated black, then the model default with each paid coating.
inline constexpr unsigned paintStride=9u;
inline constexpr unsigned defaultSwatch=0u;
inline constexpr unsigned factorySwatch=paintStride;
inline constexpr unsigned blackSwatch=factorySwatch+1u;
inline constexpr unsigned paintColorCount=unsigned(paintFinishes.size());
inline constexpr unsigned factoryPaintCode=paintStride*unsigned(paintModes.size());
inline constexpr unsigned blackPaintCode=factoryPaintCode+unsigned(paintModes.size());
inline constexpr unsigned paintCount=paintColorCount*unsigned(paintModes.size());
static_assert(paintColorCount==blackSwatch+1u && factoryPaintCode==63u && blackPaintCode==70u && paintCount<=256u);
inline constexpr bool validPaint(unsigned code) { return code<paintCount; }
inline constexpr unsigned paintBase(unsigned code) {
    if (!code || code>blackPaintCode) return defaultSwatch;
    if (code>factoryPaintCode) return blackSwatch;
    return code%paintStride ? code%paintStride : factorySwatch;
}
inline constexpr unsigned paintMode(unsigned code) {
    if (!validPaint(code)) return 0u;
    if (code>=blackPaintCode) return code-blackPaintCode;
    return code<factoryPaintCode ? code/paintStride : code-factoryPaintCode;
}
inline constexpr unsigned selectPaint(unsigned color,unsigned mode) {
    if (color>=paintColorCount || mode>=paintModes.size()) return 0u;
    if (color==factorySwatch) return mode?paintStride*mode:factoryPaintCode;
    if (color==blackSwatch) return mode?factoryPaintCode+mode:blackPaintCode;
    if (color==defaultSwatch) return mode?blackPaintCode+mode:0u;
    return color+paintStride*mode;
}
inline constexpr unsigned char vehiclePaint(unsigned char code,bool npc) {
    return npc && !code ? static_cast<unsigned char>(factoryPaintCode) : code;
}
inline constexpr bool glossyPaint(unsigned code) {
    const auto mode=Coating(paintMode(code));
    return mode!=Coating::Matte && mode!=Coating::Satin;
}
inline constexpr unsigned paintPrice(unsigned code) {
    return paintFinishes[paintBase(code)].price+paintModes[paintMode(code)].premium;
}
inline constexpr unsigned paintUnlockLevel(unsigned finish) {
    constexpr std::array<unsigned,paintFinishes.size()> levels{1,1,7,3,4,15,12,17,14,1,1};
    return validPaint(finish)?levels[paintBase(finish)]:21u;
}

inline Color paintColor(unsigned finish,Color factory,Color modelDefault=jetBlack) {
    const auto base=paintBase(finish);
    if (base==defaultSwatch) return modelDefault;
    return base==factorySwatch?factory:paintFinishes[base].color;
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
    const auto base=paintBase(finish);
    return base==factorySwatch || base==defaultSwatch ? factory : paintFinishes[base].optics;
}

inline BodyKit paintQuote(unsigned code) {
    return {paintFinishes[paintBase(code)].name,{},paintUnlockLevel(code),paintPrice(code)};
}

// Part finishes have separate saved IDs. Keep 0 for supplier, 1 for
// factory, and 2..9 for the original eight custom colors.
inline constexpr unsigned bodyFinishCount=paintStride+1u;
inline Color partFinishColor(unsigned selection,Color factory) {
    return selection>1u?paintColor(selection-1u,factory):factory;
}
inline PaintResponse partFinishResponse(unsigned selection,PaintResponse factory) {
    return selection>1u?paintResponse(selection-1u,factory):factory;
}
std::ostream& writePartFinishes(std::ostream&,const BodyStyle&);
bool readPartFinishes(std::istream&,BodyStyle&);
}
