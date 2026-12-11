"""Export the isolated Chiron to Apex Relay's three-LOD vehicle GLB."""

from collections import defaultdict
from pathlib import Path
import sys

import bpy
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from export_gtr import BATCH_TRIANGLES, atlas, extract, source_positions
from export_mustang import Glb, png
from export_nsx import append_batch


RIDE = .500
HEIGHT_SCALE = 1.212 / 1.17926
RAW_Y = np.array([-2.38583, -1.430165, 1.28084, 2.38584])
TARGET_Z = np.array([2.3865, 1.4305, -1.2805, -2.3865])
LONGITUDINAL_SCALES = -np.diff(TARGET_Z) / np.diff(RAW_Y)
BODY_LODS = (1., .48, .19)
WHEEL_LODS = (1., .64, .28)
CORNERS = ("RF", "LF", "RR", "LR")
TIRE_WIDTH = (.285, .355)
TIRE_RADIUS = (.3395, .35545)
PIVOTS = {"steering": (.390, .269, .630), "wing": (0., .338, -1.907)}

# Linear factors multiplied by the supplied atlases.
FINISH = {
    "Carbon body": ((.85, .86, .89), .54, .24),
    "Paint": ((1., 1., 1.), .25, .48),
    "Graphite trim": ((.031, .035, .043), .34, .38),
    "Undertray": ((.025, .029, .034), .60, .12),
    "Mirror": ((.60, .65, .71), .09, .92),
    "Window": ((.36, .44, .49), .095, 0.),
    "Head lens": ((.76, .86, .94), .10, 0.),
    "Tail glass": ((.37, .015, .009), .14, 0.),
    "Head reflector": ((.71, .75, .81), .21, .48),
    "Daytime ring": ((.73, .78, .85), .24, .10),
    "Tail lens": ((.56, .023, .013), .21, .14),
    "Stop lens": ((.49, .014, .009), .22, .12),
    "Reverse lens": ((.64, .69, .74), .21, .18),
    "Lamp housing": ((.68, .69, .73), .37, .31),
    "Interior trim": ((.78, .75, .73), .68, .12),
    "Cabin accent": ((.88, .80, .76), .52, .12),
    "Instruments": ((.92, .91, .88), .44, .10),
    "Badges": ((.92, .92, .96), .29, .40),
    "Grille front": ((.80, .83, .87), .55, .28),
    "Grille mesh": ((.030, .035, .041), .59, .25),
    "Grille rear": ((.83, .85, .90), .55, .22),
    "Tire": ((.79, .79, .80), .86, .02),
    "Wheel spokes": ((.76, .78, .82), .35, .65),
    "Brake carbon ceramic": ((.71, .72, .71), .56, .31),
    "Caliper": ((.075, .079, .091), .33, .49),
    "Caliper backing": ((.107, .11, .12), .49, .37),
    "Caliper badge": ((.94, .94, .96), .35, .20),
}

SOURCE_MATERIALS = {
    "CSR2_Carbon1": "Carbon body",
    "CSR2_CarPaint": "Paint",
    "CSR2_Coloured": "Graphite trim",
    "CSR2_Base": "Undertray",
    "Mirrors": "Mirror",
    "Window": "Window",
    "GlassClear": "Head lens",
    "GlassRed": "Tail glass",
    "headlight": "Head reflector",
    "Park light": "Daytime ring",
    "brake light": "Stop lens",
    "brake park light": "Tail lens",
    "CSR2_Light": "Lamp housing",
    "CSR2_Interior": "Interior trim",
    "CSR2_InteriorZone2": "Cabin accent",
    "CSR2_InteriorZone2A": "Cabin accent",
    "miter": "Instruments",
    "bottons": "Instruments",
    "CSR2_Badge": "Badges",
    "CSR2_Grille1": "Grille front",
    "CSR2_Grille2": "Grille mesh",
    "CSR2_Grille3": "Grille rear",
    "CSR2_Wheel1A_Rim": "Wheel spokes",
    "CSR2_Wheel1A_Rotor": "Brake carbon ceramic",
    "CSR2_Wheel1A_Tire": "Tire",
    "CSR2_Calliper_Color": "Caliper",
    "CSR2_CalliperZone": "Caliper backing",
    "CSR2_CalliperBadge": "Caliper badge",
}


def pixels(name):
    image = bpy.data.images[name]
    color_space = image.colorspace_settings.name
    image.colorspace_settings.name = "Non-Color"
    try:
        width, height = image.size
        rgba = np.empty(width * height * 4, dtype=np.float32)
        image.pixels.foreach_get(rgba)
        return rgba.reshape(height, width, 4)[::-1]
    finally:
        image.colorspace_settings.name = color_space


def packed_texture(glb, values, label):
    return glb.texture(png(np.uint8(np.round(np.clip(values, 0., 1.) * 255))), "image/png", label)


def cutout(glb, stem):
    color = pixels(stem + "_diff.png")[:, :, :3]
    alpha = pixels(stem + "_opac.png")[:, :, :1]
    return packed_texture(glb, np.concatenate((color, alpha), axis=-1), stem + " color and coverage")


def materials(glb):
    glb.document["extensionsUsed"] = ["KHR_materials_clearcoat", "KHR_materials_ior",
                                     "KHR_materials_transmission"]
    carbon_roughness = pixels("Carbon_Fiber_001_roughness.jpg")[:, :, 0]
    carbon_orm = packed_texture(glb, np.stack((np.ones_like(carbon_roughness),
                                 .47 + .44 * carbon_roughness, .23 + .20 * carbon_roughness), axis=-1),
                                 "Carbon fiber roughness and metallic")
    wheel_gloss = pixels("Wheel1A_gloss.png")[:, :, 0]
    wheel_ref = pixels("Wheel1A_ref.png")[:, :, 0]
    wheel_orm = packed_texture(glb, np.stack((np.ones_like(wheel_gloss),
                                .27 + .42 * (1. - wheel_gloss), .49 + .34 * wheel_ref), axis=-1),
                                "Wheel finish roughness and metallic")
    carbon_normal = next(img.name for img in bpy.data.images
                         if img.get("replaces") == "Carbon_Fiber_001_normal.jpg")
    base_maps = {
        "Carbon body": atlas(glb, "Carbon_Fiber_001_basecolor.jpg"),
        "Interior trim": atlas(glb, "Interior_diff.png"),
        "Cabin accent": atlas(glb, "Interior_diff.png"),
        "Instruments": atlas(glb, "Interior_diff.png"),
        "Lamp housing": atlas(glb, "Light_diff.png"),
        "Tire": atlas(glb, "Wheel1A_diff.png"),
        "Wheel spokes": atlas(glb, "Wheel1A_diff.png"),
        "Brake carbon ceramic": atlas(glb, "Wheel1A_diff.png"),
    }
    normals = {
        "Carbon body": (carbon_normal, .42),
        "Wheel spokes": ("Wheel1_nrml.png", .41),
        "Brake carbon ceramic": ("Wheel1_nrml.png", .59),
        "Tire": ("Wheel1_nrml.png", .88),
        "Interior trim": ("Interior_nrml.png", .62),
        "Cabin accent": ("Interior_nrml.png", .55),
        "Badges": ("Badge_nrml.png", .62),
        "Grille front": ("Grille1_nrml.png", .54),
        "Grille mesh": ("Grille2_nrml.png", .52),
        "Grille rear": ("Grille3_nrml.png", .47),
    }
    masks = {"Badges": "Badge", "Grille front": "Grille1", "Grille rear": "Grille3",
             "Caliper badge": "CalliperBadge"}
    coats = {"Carbon body": (.96, .13), "Paint": (.97, .125),
             "Graphite trim": (.64, .22), "Wheel spokes": (.58, .26)}
    transmission = {"Window": .91, "Head lens": .89, "Tail glass": .76}
    indices = {}
    for name, (color, roughness, metallic) in FINISH.items():
        pbr = {"baseColorFactor": [*color, 1.], "roughnessFactor": roughness,
               "metallicFactor": metallic}
        material = {"name": name, "pbrMetallicRoughness": pbr}
        if name in base_maps:
            pbr["baseColorTexture"] = base_maps[name]
        if name in normals:
            tex, scale = normals[name]
            material["normalTexture"] = {**atlas(glb, tex), "scale": scale}
        if name in masks:
            pbr["baseColorTexture"] = cutout(glb, masks[name])
            material.update(alphaMode="MASK", alphaCutoff=.45, doubleSided=True)
        if name in coats:
            coat, smoothness = coats[name]
            material["extensions"] = {"KHR_materials_clearcoat": {
                "clearcoatFactor": coat, "clearcoatRoughnessFactor": smoothness}}
        if name in transmission:
            material["extensions"] = {
                "KHR_materials_transmission": {"transmissionFactor": transmission[name]},
                "KHR_materials_ior": {"ior": 1.51},
            }
            material["doubleSided"] = True
        if name in {"Carbon body", "Wheel spokes"}:
            pbr.update(roughnessFactor=1., metallicFactor=1.,
                       metallicRoughnessTexture=carbon_orm if name == "Carbon body" else wheel_orm)
        if name == "Instruments":
            material["emissiveTexture"] = atlas(glb, "Interior_emissive.png")
            material["emissiveFactor"] = [.80, .77, .70]
        indices[name] = len(glb.document["materials"])
        glb.document["materials"].append(material)
    return indices


def body_coordinates(points):
    x, y, z = points.T
    scale = LONGITUDINAL_SCALES[np.searchsorted(RAW_Y[1:-1], y)]
    return (np.column_stack((x, z * HEIGHT_SCALE - RIDE, np.interp(y, RAW_Y, TARGET_Z))),
            np.column_stack((np.ones_like(x), np.full_like(x, HEIGHT_SCALE), scale)))


def wheel_coordinates(points, center, sizes):
    return ((points - center)[:, [0, 2, 1]] * sizes * (1., 1., -1.),
            np.broadcast_to(sizes, points.shape))


def source_group(name, material):
    if name.startswith("Trunk_"):
        return "hood_trim"
    if name.startswith("Spoiler_Hinge2_"):
        return "wing"
    if name.startswith("Spoiler_Hinge"):
        return "wing_strut"
    if name.startswith("SteeringWheel_"):
        return "steering"
    if name.startswith(("DoorRF_", "DoorLF_")):
        side = "neg" if name.startswith("DoorRF_") else "pos"
        if material == "Window":
            return f"window_side_{side}"
        if material in {"Head lens", "Mirror"}:
            return f"mirror_{side}"
    return "body"


def split_by_location(obj, group, material, data):
    if obj not in {"Glass", "Light.002"} or material not in {
        "Window", "Head lens", "Tail glass", "Lamp housing", "Daytime ring",
        "Head reflector", "Tail lens", "Stop lens",
    }:
        yield (group, material), data
        return
    triangles = data.reshape(-1, 3, 8)
    x, y, z = triangles[:, :, :3].mean(axis=1).T
    if material == "Window":
        yield ("windshield", material), triangles[z > .16].reshape(-1, 8)
        yield ("window_rear", material), triangles[z <= .16].reshape(-1, 8)
        return
    front = z > 1.53
    rear = z < -1.74
    side_lamps = rear & (abs(x) > .43)
    for side, mask in (("neg", x < 0.), ("pos", x >= 0.)):
        yield (f"headlamp_{side}", material), triangles[front & mask].reshape(-1, 8)
        back = triangles[side_lamps & mask].reshape(-1, 8)
        yield (f"taillamp_{side}", "Reverse lens" if material == "Head lens" else material), back
    back = triangles[rear & ~side_lamps].reshape(-1, 8)
    yield ("rear_deck", "Reverse lens" if material == "Head lens" else material), back
    yield ("body", material), triangles[~(front | rear)].reshape(-1, 8)


def export(path):
    wheels = [bpy.data.objects["Wheel_01_" + corner] for corner in CORNERS]
    calipers = [bpy.data.objects["Caliper" + corner] for corner in CORNERS]
    tire_geometry = []
    for i, obj in enumerate(wheels):
        points = source_positions(obj, obj.data)
        lo, hi = points.min(axis=0), points.max(axis=0)
        width, length, height = hi - lo
        axle = i // 2
        tire_geometry.append(((lo + hi) / 2., np.array([
            TIRE_WIDTH[axle] / width, 2. * TIRE_RADIUS[axle] / height, 2. * TIRE_RADIUS[axle] / length,
        ])))

    glb = Glb()
    ids = materials(glb)
    chassis = [obj for obj in bpy.context.scene.objects
               if obj not in wheels and obj not in calipers and not obj.name.endswith("GlassInside")]
    for level in range(3):
        batches = defaultdict(list)

        def collect(obj, ratio, transform, group):
            slots = [SOURCE_MATERIALS[item.name] for item in obj.data.materials]
            for (part, material), chunks in extract(obj, ratio, transform,
                    lambda slot: (group or source_group(obj.name, slots[slot]), slots[slot])).items():
                if part.startswith("mirror_") and material == "Head lens":
                    material = "Mirror"
                for batch in chunks:
                    for key, selected in split_by_location(obj.name, part, material, batch):
                        if len(selected):
                            batches[key].append(selected)

        for obj in chassis:
            ratio = BODY_LODS[level] if len(obj.data.polygons) > 400 else 1.
            collect(obj, ratio, body_coordinates, None)
        for corner, (center, sizes) in enumerate(tire_geometry):
            def transform(points):
                return wheel_coordinates(points, center, sizes)

            collect(wheels[corner], WHEEL_LODS[level], transform, f"wheel{corner}")
            collect(calipers[corner], BODY_LODS[level], transform, f"brake{corner}")

        primitives = defaultdict(list)
        counts = 0
        for (group, material), chunks in sorted(batches.items()):
            data = np.concatenate(chunks)
            if group in PIVOTS:
                data[:, :3] -= PIVOTS[group]
            for start in range(0, len(data), 3 * BATCH_TRIANGLES):
                primitives[group].append(append_batch(glb, data[start:start + 3 * BATCH_TRIANGLES], ids[material]))
            counts += len(data) // 3
        for group, parts in primitives.items():
            glb.mesh(f"LOD{level}/{group}", parts, PIVOTS.get(group))
        print(f"Chiron LOD{level}: {counts:,} triangles in {len(primitives)} moving and static groups")
    glb.save(path)
    print(f"Saved {path.name} ({path.stat().st_size / 2**20:.1f} MiB)")


if __name__ == "__main__":
    export(Path(sys.argv[sys.argv.index("--") + 1]).resolve())
