#include "career_head_art.hpp"

#include <frontier/platform.hpp>
#include <jsd/assets.hpp>

#include <stdexcept>

namespace relay {

CareerHeadArt::CareerHeadArt(gfx::Renderer& renderer,unsigned character):renderer_(renderer) {
    const auto path=rf::executableDirectory()/"assets"/"career"/careerHeadAssets.at(character);
    const auto model=jsd::loadGltf(path);
    if (model.meshes.size()!=3u) throw std::runtime_error("Unexpected career character model");
    parts_.reserve(model.meshes.size());
    const auto texture=[&](int index,bool srgb) {
        if (index<0) return gfx::TextureId{};
        const auto& pixels=model.images.at(std::size_t(index));
        const auto result=renderer_.createTexture(pixels.width,pixels.height,pixels.rgba,srgb);
        textures_.push_back(result);
        return result;
    };
    textures_.reserve(model.meshes.size()*3u);
    try {
        for (const auto& group:model.meshes) {
            const auto& source=model.materials.at(std::size_t(group.material));
            auto material=source.material;
            material.albedoTexture=texture(source.albedo,true);
            material.normalTexture=texture(source.normal,false);
            material.ormTexture=texture(source.orm,false);
            material.castShadow=material.castLocalShadow=false;
            material.surfaceWorld=false;
            if (source.name=="Skin") {
                material.diffuseWrap=.12f;
                material.subsurface=.28f;
                material.subsurfaceRadius=.005f;
                material.subsurfaceColor={.82f,.46f,.34f,1.f};
                material.roughness=.54f;
                material.clearcoat=.08f;
                material.clearcoatRoughness=.36f;
                material.detail={384.f,.019f,.044f,.09f};
            } else if (source.name=="Hair") {
                material.roughness=.56f;
                material.anisotropy=.32f;
                material.sheen=.08f;
            } else if (source.name=="Eyes") {
                material.roughness=.18f;
                material.clearcoat=.45f;
                material.clearcoatRoughness=.13f;
                material.probeReflectionsOnly=true;
            }
            for (const auto& vertex:group.vertices)
                if (vertex.p.y>.12f) seatScale_=std::min(seatScale_,.114f/vertex.p.y);
            const auto indexed=gfx::indexTriangleSoup(group.vertices);
            parts_.push_back({renderer_.createIndexedMesh(indexed.vertices,indexed.indices),material});
        }
    } catch (...) {
        release();
        throw;
    }
}

CareerHeadArt::~CareerHeadArt() { release(); }

void CareerHeadArt::release() {
    for (const auto& part:parts_) renderer_.destroyMesh(part.mesh);
    for (const auto texture:textures_) renderer_.destroyTexture(texture);
}
}
