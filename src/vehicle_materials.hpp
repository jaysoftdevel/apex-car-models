#pragma once

#include "paint_finishes.hpp"
#include <frontier/renderer.hpp>
#include <algorithm>
#include <cmath>
#include <string_view>

namespace relay::vehicle_material {

enum class OpticalSurface { Solid, Windshield, SideGlass, RoofGlass, HeadCover, TailCover };

inline OpticalSurface opticalSurface(std::string_view group,std::string_view material,bool integratedRoof) {
    if (material=="Window") {
        if (group=="windshield") return OpticalSurface::Windshield;
        if (group=="window_rear" || group=="window_side_neg" || group=="window_side_pos")
            return OpticalSurface::SideGlass;
        if (group=="window_roof" || (integratedRoof && group=="body")) return OpticalSurface::RoofGlass;
    }
    if (material=="Head cover" && (group=="headlamp_neg" || group=="headlamp_pos"))
        return OpticalSurface::HeadCover;
    if (material=="Tail cover" && (group=="taillamp_neg" || group=="taillamp_pos"))
        return OpticalSurface::TailCover;
    return OpticalSurface::Solid;
}

inline bool cabinGlass(OpticalSurface surface) {
    return surface==OpticalSurface::Windshield || surface==OpticalSurface::SideGlass || surface==OpticalSurface::RoofGlass;
}

inline void seal(rf::gfx::Material& material) {
    if (material.alphaMode!=rf::gfx::AlphaMode::Opaque) material.castShadow=true;
    material.alphaMode=rf::gfx::AlphaMode::Opaque;
    material.albedo.a=1.f;
    material.glassIOR=0.f;
    material.glassThickness=0.f;
    material.glassReflectance=0.f;
    material.grazingOpacity=0.f;
}

inline PaintResponse factoryPaint(const rf::gfx::Material& material) {
    return factoryPaintResponse(material.metallic,material.roughness,material.clearcoat,material.clearcoatRoughness);
}

inline void paint(rf::gfx::Material& material,Color color,PaintResponse response,float wetness,float dirt) {
    const float water=rf::clamp(wetness);
    const float dust=rf::clamp(dirt)*(1.f-water*.48f);
    material.albedo=color;
    material.roughness=response.roughness;
    material.metallic=response.metallic;
    material.clearcoat=response.coat*(1.f-.24f*dust);
    // Break up a perfectly smooth clearcoat with the variance of the resin,
    // dirt and water beads. The engine still resolves the gloss with its usual
    // probe, and rain cannot turn a polished panel into a pin-sharp mirror.
    const float coatVariance=.0042f+.010f*water+.040f*dust*dust;
    material.clearcoatRoughness=std::sqrt(response.coatRoughness*response.coatRoughness+coatVariance);
    material.wetness=.28f*water;
    material.dust=.52f*dust;
    // Sampled in chassis space so the clear resin's subtle texture travels
    // with the panel without adding broad mottling to livery textures.
    material.detail={310.f,.021f,.008f,.019f};
    material.probeReflectionsOnly=true;
}

inline void rubber(rf::gfx::Material& material,float wetness,float dirt) {
    if (!material.albedoTexture.value) {
        material.albedo.r*=.74f;
        material.albedo.g*=.74f;
        material.albedo.b*=.74f;
    }
    material.metallic=0.f;
    material.roughness=rf::clamp(material.roughness,.71f,.94f);
    material.normalScale=std::min(material.normalScale,.86f);
    material.clearcoat=0.f;
    material.clearcoatRoughness=.48f;
    material.wetness=.21f*rf::clamp(wetness);
    material.dust=.32f*rf::clamp(dirt);
    material.indirectSpecular=.73f;
    material.detail={245.f,.13f,.073f,.115f};
}

inline void carbon(rf::gfx::Material& material,float wetness,float dirt) {
    material.metallic=std::min(material.metallic,material.ormTexture.value?.68f:.32f);
    if (!material.ormTexture.value)
        material.roughness=rf::clamp(material.roughness+.03f,.25f,.56f);
    material.wetness=rf::clamp(wetness)*.29f;
    material.dust=rf::clamp(dirt)*.31f;
    material.anisotropy=.34f;
    if (material.clearcoat>.35f) {
        material.probeReflectionsOnly=true;
        material.clearcoatRoughness=std::max(.14f,material.clearcoatRoughness);
    }
}

}
