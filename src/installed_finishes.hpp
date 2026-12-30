#pragma once

#include "vehicle_materials.hpp"
#include <charconv>

namespace relay::vehicle_material {

struct BodyPigment {
    unsigned reference{};
    bool imported{}, mixed{};
};
inline BodyPigment bodyPigment(std::string_view name) {
    // The converter records the representative sqrt-linear RGB on the
    // material, never on a wheel, lamp or protected component.
    const bool mixed=name.starts_with("Paint atlas ");
    if (!mixed && !name.starts_with("Paint panel ")) return {};
    name.remove_prefix(std::string_view("Paint panel ").size());
    if (name.size()!=6) return {};
    unsigned key{};
    const auto parsed=std::from_chars(name.data(),name.data()+name.size(),key,16);
    if (parsed.ec!=std::errc{} || parsed.ptr!=name.data()+name.size()) return {};
    return {key,true,mixed};
}

inline void setRefinish(rf::gfx::Material& material,BodyPigment pigment,const rf::gfx::Material& selected,
                        unsigned code) {
    const auto mode=Coating(paintMode(code));
    const auto byte=[](float x) { return unsigned(rf::clamp(x)*255.f+.5f); };
    const auto rgb=[&](float r,float g,float b) { return float((byte(r)<<16u)|(byte(g)<<8u)|byte(b)); };
    const auto target=selected.albedo;
    const unsigned effect=mode==Coating::Pearl?2u:mode==Coating::Shift?3u:1u;
    const unsigned flags=effect|(pigment.mixed?4u:0u)|((!pigment.imported || paintBase(code)==factorySwatch)?8u:0u);
    material.refinish={float(pigment.reference),
        rgb(std::sqrt(rf::clamp(target.r)),std::sqrt(rf::clamp(target.g)),std::sqrt(rf::clamp(target.b))),
        rgb(selected.roughness,selected.metallic,selected.clearcoat),
        float((flags<<8u)|byte(selected.clearcoatRoughness))};
}

// Polish the selected paint before packing it. On a shared GLB atlas the
// shader replaces both roughness values inside the paint mask. Changing the
// source material afterwards would polish only the surrounding trim.
inline void playerLacquer(rf::gfx::Material& material,float wetness,float dirt) {
    const float clean=1.f-rf::clamp(dirt)*(1.f-.43f*rf::clamp(wetness));
    material.roughness=std::max(.14f,material.roughness*(1.f-.21f*clean));
    material.clearcoat=rf::mix(material.clearcoat,1.f,.72f*clean);
    material.clearcoatRoughness=std::max(.078f,material.clearcoatRoughness*(1.f-.25f*clean));
    material.indirectSpecular=rf::mix(material.indirectSpecular,1.f,.95f*clean);
}

// Shared by the pre-device presentation and the normal vehicle renderer.
inline void installedPaint(rf::gfx::Material& material,Color base,const BodyStyle& style,
                           CrashPart panel,float wetness,float dirt,BodyPigment pigment={},bool player=true) {
    auto paint=base;
    auto response=paintResponse(style.paint,vehicle_material::factoryPaint(material));
    const auto kit=panel==CrashPart::Hood?style[BodyPart::Hood]:
        panel==CrashPart::FrontBumper?style[BodyPart::FrontBumper]:
        panel==CrashPart::RearBumper?style[BodyPart::RearBumper]:0u;
    if (kit && kit<bodyOptionCount) {
        constexpr std::array finishes{PaintResponse{.04f,.52f,.40f,.35f},
            PaintResponse{.12f,.31f,.70f,.20f},PaintResponse{.28f,.22f,.91f,.14f}};
        constexpr std::array hoodColors{Color{.10f,.12f,.13f,1.f},Color{.075f,.090f,.105f,1.f},
            Color{.085f,.096f,.104f,1.f}};
        const float shade=std::array{.54f,.80f,.94f}[kit-1u];
        paint=panel==CrashPart::Hood?hoodColors[kit-1u]:Color{paint.r*shade,paint.g*shade,paint.b*shade,paint.a};
        response=finishes[kit-1u];
        if (panel==CrashPart::Hood && kit==3u) response={.20f,.43f,.57f,.24f};
    }
    const bool factory=style.paint==factoryPaintCode;
    const auto apply=[&](rf::gfx::Material& target) {
        vehicle_material::paint(target,paint,response,wetness,dirt);
        if (player && !factory && !kit && glossyPaint(style.paint))
            playerLacquer(target,wetness,dirt);
    };
    if (pigment.imported) {
        material.wetness=rf::clamp(wetness);
        material.dust=rf::clamp(dirt);
        if (factory) return; // Factory restores the exact authored maps.
        auto selected=material;
        apply(selected);
        // Keep the original material as the substrate for windows, trim
        // and decals sharing a single texture with the body.
        setRefinish(material,pigment,selected,style.paint);
        material.probeReflectionsOnly=true;
    } else {
        apply(material);
        if (!factory && !kit) {
            // Dedicated panels already have the selected base tint.
            // Retain their modulation and supply only the new optics.
            setRefinish(material,{},material,style.paint);
        }
    }
}

inline void installedTint(rf::gfx::Material& material,const BodyStyle& style,bool rear) {
    const unsigned tint=style[BodyPart::Tint];
    if (tint && tint<bodyOptionCount) {
        const float transmission=std::array{.86f,.69f,rear?.42f:.77f}[tint-1u];
        const float opacity=std::array{.065f,.13f,rear?.27f:.095f}[tint-1u];
        material.albedo.r*=transmission*(tint==2u?.91f:1.f);
        material.albedo.g*=transmission;
        material.albedo.b*=transmission;
        material.albedo.a=std::min(.51f,material.albedo.a+opacity);
    }
}

inline void installedRims(rf::gfx::Material& material,const BodyStyle& style) {
    const unsigned finish=style[BodyPart::Rims];
    if (finish && finish<bodyOptionCount) {
        constexpr std::array colors{Color{.16f,.18f,.20f,1.f},Color{.62f,.66f,.69f,1.f},
            Color{.61f,.41f,.225f,1.f}};
        material.albedo=colors[finish-1u];
        material.roughness=std::array{.39f,.27f,.32f}[finish-1u];
        material.metallic=std::array{.38f,.76f,.60f}[finish-1u];
        material.clearcoat=.32f;
    }
}
}
