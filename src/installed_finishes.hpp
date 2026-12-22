#pragma once

#include "vehicle_materials.hpp"

namespace relay::vehicle_material {

// Shared by the pre-device presentation and the normal vehicle renderer.
inline void installedPaint(rf::gfx::Material& material,Color base,const BodyStyle& style,
                           CrashPart panel,float wetness,float dirt) {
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
    vehicle_material::paint(material,paint,response,wetness,dirt);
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
