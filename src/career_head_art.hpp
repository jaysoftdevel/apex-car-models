#pragma once

#include "geometry.hpp"

#include <array>
#include <string_view>

namespace relay {

inline constexpr std::array<std::string_view,6> careerHeadAssets{
    "mira.glb","jonah.glb","nadia.glb","elias.glb","tessa.glb","owen.glb"
};

class CareerHeadArt {
public:
    struct Part { gfx::MeshId mesh; gfx::Material material; };

    CareerHeadArt(gfx::Renderer&,unsigned character);
    ~CareerHeadArt();
    CareerHeadArt(const CareerHeadArt&)=delete;
    CareerHeadArt& operator=(const CareerHeadArt&)=delete;

    std::span<const Part> parts() const { return parts_; }
    float seatScale() const { return seatScale_; }

private:
    void release();
    gfx::Renderer& renderer_;
    std::vector<Part> parts_;
    std::vector<gfx::TextureId> textures_;
    float seatScale_=.85f;
};
}
