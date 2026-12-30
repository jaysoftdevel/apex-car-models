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
    if (material=="Tail cover" && (group=="taillamp_neg" || group=="taillamp_pos" || group=="rear_deck" || group=="bumper_rear"))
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
    const float film=water*water;
    const float droplets=water*(1.f-water);
    const float dust=rf::clamp(dirt)*(1.f-film*.49f);
    material.albedo=color;
    // Keep the broad pigmented lobe distinct from the tight resin layer.
    // The renderer already smooths a wet surface, so applying that again
    // here turned the two highlights into one large white patch.
    material.roughness=std::clamp(response.roughness+.024f*response.coat+.094f*dust,.09f,.95f);
    material.indirectSpecular=rf::mix(.94f,1.f,response.metallic)*(1.f-.19f*dust);
    material.metallic=response.metallic;
    material.clearcoat=rf::mix(response.coat,.995f,.18f*film)*(1.f-.38f*dust);
    // Droplets spread a resin highlight while a continuous film smooths its
    // fine texture. Variance keeps the glossy lobe wide enough to sample.
    // A clean lacquer image has a tight lobe. Dirt and isolated beads
    // broaden luminous signs more than a continuous sheet of water.
    const float coatVariance=.0024f+.017f*droplets+.073f*dust*dust;
    material.clearcoatRoughness=std::max(.105f,
        std::sqrt(response.coatRoughness*response.coatRoughness*(.80f-.29f*film)+coatVariance));
    material.normalScale*=1.f-.24f*film-.17f*dust;
    material.wetness=.30f*water;
    material.wetnessVariation=.46f;
    material.dust=.46f*dust;
    const float metallic=rf::clamp(response.metallic);
    const float flake=(.62f+1.25f*metallic)*(1.f-.57f*film)*(1.f-.28f*dust);
    // The renderer filters the grain at the pixel footprint. Sample it in
    // chassis space so highlights move with the car and match across panels.
    // Pearl and metallic flakes are mostly visible as roughness variation.
    // The coarser coat texture remains visible at chase camera distances.
    material.detail={rf::mix(232.f,158.f,metallic),.041f*flake,.016f*flake,
                     .057f*flake+.055f*droplets+.06f*dust};
    material.probeReflectionsOnly=true;
}

// Tune the existing lobes after the selected finish, rain and road film.
// Retain a roughness floor so small traffic highlights remain filtered.
inline void npcLacquer(rf::gfx::Material& material) {
    material.roughness=std::max(.09f,.81f*material.roughness);
    material.clearcoatRoughness=std::max(.095f,.82f*material.clearcoatRoughness);
    material.clearcoat=rf::mix(material.clearcoat,1.f,.26f);
    material.indirectSpecular=rf::mix(material.indirectSpecular,1.f,.34f);
    material.metallic=rf::mix(material.metallic,1.f,.075f);
}

inline void npcGlass(rf::gfx::Material& material,OpticalSurface surface,bool rear) {
    if (!cabinGlass(surface)) return;
    const bool front=surface==OpticalSurface::Windshield;
    const bool roof=surface==OpticalSurface::RoofGlass;
    // Compound transmission with installed tint. Keep some cabin detail
    // through the windshield, with a darker rear, side and roof film.
    const float pass=front?.49f:roof?.25f:rear?.29f:.34f;
    material.albedo.a=1.f-(1.f-material.albedo.a)*pass;
    material.albedo.r*=.085f;
    material.albedo.g*=.115f;
    material.albedo.b*=.145f;
    material.glassReflectance=front?.135f:.185f;
    material.grazingOpacity=front?.23f:.32f;
    material.roughness=std::max(.069f,.82f*material.roughness);
}

struct LampCoverResponse {
    float transmission, surfaceHaze;
};

inline LampCoverResponse lampCoverResponse(float wetness,float dirt,float intact) {
    const float water=rf::clamp(wetness);
    const float contamination=.12f*rf::clamp(dirt)*(1.f-.38f*water)+.036f*water;
    return {1.f-contamination,
        contamination+.18f*water*(1.f-water)+.29f*(1.f-rf::clamp(intact))};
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
    // A damp sidewall has a broad sheen. Water fills the small rubber grain first.
    const float sheen=rf::clamp(wetness)*(1.f-.5f*rf::clamp(dirt));
    material.roughness-=.105f*sheen;
    material.indirectSpecular+=.14f*sheen;
    material.detail={178.f,.14f,.088f-.038f*sheen,.135f};
}

inline void carbon(rf::gfx::Material& material,float wetness,float dirt) {
    material.metallic=std::min(material.metallic,material.ormTexture.value?.68f:.32f);
    if (!material.ormTexture.value)
        material.roughness=rf::clamp(material.roughness+.03f,.25f,.56f);
    material.wetness=rf::clamp(wetness)*.29f;
    material.dust=rf::clamp(dirt)*.31f;
    material.anisotropy=.43f;
    material.detail={214.f,.040f,.016f,.085f};
    if (material.clearcoat>.35f) {
        material.probeReflectionsOnly=true;
        material.clearcoatRoughness=std::max(.14f,material.clearcoatRoughness);
    }
}

inline void moldedTrim(rf::gfx::Material& material,bool grille,float wetness,float dirt) {
    material.roughness=std::max(material.roughness,grille?.59f:.35f);
    material.clearcoat=std::min(material.clearcoat,grille?.12f:.55f);
    if (!material.normalTexture.value)
        material.detail=grille?rf::gfx::MaterialDetail{145.f,.073f,.041f,.076f}:
            rf::gfx::MaterialDetail{185.f,.063f,.038f,.082f};
    material.wetness=wetness*(grille?.12f:.22f);
    material.dust=dirt*(grille?.43f:.33f);
}

inline void upholstery(rf::gfx::Material& material,bool cloth) {
    material.metallic=0.f;
    material.roughness=std::max(material.roughness,cloth?.78f:.50f);
    material.clearcoat=0.f;
    material.indirectSpecular=cloth?.46f:.63f;
    if (!material.normalTexture.value)
        material.detail=cloth?rf::gfx::MaterialDetail{172.f,.096f,.056f,.10f}:
            rf::gfx::MaterialDetail{191.f,.062f,.020f,.092f};
}

}
