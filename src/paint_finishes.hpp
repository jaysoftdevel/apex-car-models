#pragma once

#include "vehicle.hpp"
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
    PaintFinish{"Graphite metallic",{.09f,.118f,.15f,1.f},380,{.38f,.31f,.92f,.167f}},
    PaintFinish{"Pearl white",{.82f,.86f,.91f,1.f},860,{.15f,.34f,.93f,.170f}},
    PaintFinish{"Laguna blue",{.026f,.22f,.49f,1.f},740,{.24f,.30f,.93f,.151f}},
    PaintFinish{"British green",{.033f,.195f,.105f,1.f},740,{.075f,.33f,.92f,.176f}},
    PaintFinish{"Candy cherry",{.57f,.033f,.070f,1.f},980,{.23f,.30f,.97f,.130f}},
    PaintFinish{"Brushed silver",{.60f,.65f,.72f,1.f},840,{.47f,.37f,.84f,.212f}},
    PaintFinish{"Copper sunset",{.68f,.27f,.080f,1.f},980,{.35f,.31f,.94f,.151f}},
    PaintFinish{"Midnight violet",{.18f,.077f,.29f,1.f},890,{.31f,.31f,.93f,.159f}}
};

inline constexpr unsigned paintUnlockLevel(unsigned finish) {
    constexpr std::array<unsigned,paintFinishes.size()> levels{1,1,7,3,4,15,12,17,14};
    return finish<levels.size()?levels[finish]:21u;
}

inline Color paintColor(unsigned finish,Color factory) {
    return finish>0 && finish<paintFinishes.size()?paintFinishes[finish].color:factory;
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
    return finish>0 && finish<paintFinishes.size()?paintFinishes[finish].optics:factory;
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
