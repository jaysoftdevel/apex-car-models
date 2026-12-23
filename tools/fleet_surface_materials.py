"""Bake compact, opaque vehicle finishes with tileable material grain."""

from copy import deepcopy
from functools import lru_cache
from math import tau

import numpy as np
from scipy.ndimage import gaussian_filter

from export_mustang import png


GLAZING = {
    "Window": {"windshield", "window_roof", "window_rear", "window_side_neg", "window_side_pos"},
    "Head cover": {"headlamp_neg", "headlamp_pos"},
    "Tail cover": {"taillamp_neg", "taillamp_pos"},
}
TRANSMISSION_EXTENSIONS = {"KHR_materials_transmission", "KHR_materials_volume", "KHR_materials_ior"}

GRAIN = {
    "Black leather": ("Black leather grain", .47),
    "Steering rim": ("Black leather grain", .47),
    "Seat cloth": ("Seat cloth grain", .52),
    "Soft dash": ("Soft dash grain", .40),
    "Coated trim": ("Moulded trim grain", .37),
    "Tire": ("Tire grain", .62),
}


def repeat_grid(size):
    axis = (np.arange(size, dtype=np.float32) + .5) / size
    return np.meshgrid(axis, axis)


def grain(size, seed, softness):
    field = gaussian_filter(np.random.default_rng(seed).standard_normal((size, size)), softness, mode="wrap")
    return np.clip(field / field.std(), -3., 3.)


def encoded_normal(height):
    x = .5 * (np.roll(height, 1, axis=1) - np.roll(height, -1, axis=1))
    y = .5 * (np.roll(height, 1, axis=0) - np.roll(height, -1, axis=0))
    normals = np.stack((x, y, np.ones_like(x)), axis=2)
    normals /= np.linalg.norm(normals, axis=2, keepdims=True)
    return np.rint(255. * (.5 * normals + .5)).astype(np.uint8)


@lru_cache(maxsize=None)
def finish_image(name):
    if name == "Clear lacquer roughness":
        # glTF stores roughness in the green channel. Keep the two other
        # channels neutral so an OEM color or workshop finish is undisturbed.
        film = grain(256, 8261, 12.) + .27 * grain(256, 8262, 1.65)
        pixels = np.full((256, 256, 3), 255, dtype=np.uint8)
        pixels[:, :, 1] = np.rint(248. + 2. * film)
        return png(pixels)
    if name == "Tire sidewall finish":
        u, v = repeat_grid(256)
        scuff = .8 * np.cos(tau * (v + .14 * np.cos(2. * tau * u))) + .7 * grain(256, 2119, 8.)
        # Dark rubber remains neutral. Faint warm mold release and colder
        # wear shift only the surface tint, never the material's opacity.
        pixels = np.rint(np.array([225., 226., 228.]) + scuff[:, :, None]).astype(np.uint8)
        return png(pixels)

    size = 256 if name in ("Tire grain", "Moulded trim grain") else 128
    u, v = repeat_grid(size)
    if name == "Black leather grain":
        field = grain(size, 4217, 1.65)
        height = .115 * np.tanh(.92 * field) + .026 * grain(size, 2113, 3.4)
    elif name == "Seat cloth grain":
        warp = np.cos(tau * 16. * u)
        weft = np.cos(tau * 18. * v)
        height = .073 * warp * weft + .021 * grain(size, 1663, 1.80)
    elif name == "Soft dash grain":
        height = .092 * np.tanh(.9 * grain(size, 6143, 1.95)) + .019 * grain(size, 2713, 4.2)
    elif name == "Moulded trim grain":
        height = .072 * np.tanh(grain(size, 2543, 1.30)) + .020 * grain(size, 7481, 3.6)
    elif name == "Carbon twill grain":
        warp = np.cos(tau * 14. * u)
        weft = np.cos(tau * 14. * v)
        crossover = .5 + .5 * np.cos(tau * 7. * (u - v))
        height = .074 * (crossover * warp + (1. - crossover) * weft)
    elif name == "Tire grain":
        grooves = .5 + .5 * np.cos(tau * (9. * u + 2. * v + .33 * np.cos(tau * v)))
        height = .032 * grain(size, 1447, 1.55) - .12 * grooves ** 7
    else:
        raise ValueError(f"Unknown fleet finish {name}")
    return png(encoded_normal(height))


def opacity(material, clear):
    pbr = material.setdefault("pbrMetallicRoughness", {})
    if clear:
        # glTF transmission and alpha blending are independent. Retain the
        # authored transparent dielectric on the three fitted optical slots.
        return
    material["alphaMode"] = "OPAQUE"
    material.pop("alphaCutoff", None)
    color = list(pbr.get("baseColorFactor", (1., 1., 1., 1.)))
    color[3] = 1.
    pbr["baseColorFactor"] = color
    extensions = material.get("extensions", {})
    for extension in TRANSMISSION_EXTENSIONS:
        extensions.pop(extension, None)
    if not extensions:
        material.pop("extensions", None)


def set_finish(material, texture, on_wheel):
    name = material["name"]
    pbr = material["pbrMetallicRoughness"]
    if name == "Tire" and not on_wheel:
        # Some non-wheel trim shares the rubber material. Only the rigged
        # tires have the cylindrical UV layout used by the tread maps.
        material.pop("normalTexture", None)
        return
    grain_map = GRAIN.get(name)
    if name.startswith("Carbon"):
        grain_map = ("Carbon twill grain", .42)
    if grain_map:
        image, strength = grain_map
        material["normalTexture"] = {"index": texture(image), "scale": strength}
    if name == "Tire":
        pbr["baseColorTexture"] = {"index": texture("Tire sidewall finish")}
    if name.startswith("Paint") or name == "Pearl stripe":
        pbr["metallicRoughnessTexture"] = {"index": texture("Clear lacquer roughness")}
    if name == "Coated trim":
        pbr["roughnessFactor"] = max(.37, pbr.get("roughnessFactor", 1.))


def read_accessor(writer, index):
    item = writer.document["accessors"][index]
    view = writer.document["bufferViews"][item["bufferView"]]
    width = {"SCALAR": 1, "VEC2": 2, "VEC3": 3}[item["type"]]
    dtype = {5126: "<f4", 5123: "<u2", 5125: "<u4"}[item["componentType"]]
    offset = view.get("byteOffset", 0) + item.get("byteOffset", 0)
    return np.frombuffer(writer.binary, dtype, item["count"] * width, offset).copy().reshape(-1, width)


def repair_tire_uv(writer, primitive):
    attributes = primitive["attributes"]
    old_uv = read_accessor(writer, attributes["TEXCOORD_0"])
    if np.min(np.ptp(old_uv, axis=0)) > .01:
        return False
    original = read_accessor(writer, primitive["indices"]).reshape(-1, 3)
    x, y, z = read_accessor(writer, attributes["POSITION"]).T
    # The game's wheel meshes are centred at their translated rig node.
    around = np.arctan2(y, z) / tau + .5
    angle = around[original]
    split = (np.ptp(angle, axis=1, keepdims=True) > .5) & (angle < .5)
    corners = np.column_stack((original.ravel(), split.ravel()))
    vertices, remapped = np.unique(corners, axis=0, return_inverse=True)
    points, crossing = vertices.T
    uv = np.column_stack((6. * (around[points] + crossing), 4.2 * x[points] + 1.1 * np.hypot(y[points], z[points])))
    for name in ("POSITION", "NORMAL"):
        value = read_accessor(writer, attributes[name])[points]
        attributes[name] = writer.accessor(value, 3, 5126, name == "POSITION")
    attributes["TEXCOORD_0"] = writer.accessor(uv, 2, 5126)
    width = 5123 if len(vertices) <= 65536 else 5125
    primitive["indices"] = writer.accessor(remapped, 1, width)
    return True


def refine_materials(writer, model):
    """Apply authored finishes once per material and restrict optical transmission."""
    doc = writer.document
    materials = doc["materials"]
    authored = {}
    repaired_wheels = 0
    parts = {node["name"]: doc["meshes"][node["mesh"]]["primitives"] for node in doc["nodes"]
             if "mesh" in node and node["name"].startswith(("LOD0/", "LOD1/", "LOD2/"))}

    @lru_cache(maxsize=None)
    def texture(name):
        return writer.texture(finish_image(name), "image/png", name)["index"]

    for part, primitives in parts.items():
        level, group = part.split("/", 1)
        has_cabin = bool(parts.get(f"{level}/cabin"))
        has_liner = any(materials[p["material"]]["name"] == "Optical liner" for p in primitives)
        for primitive in primitives:
            index = primitive["material"]
            source = materials[index]
            name = source["name"]
            if name == "Window":
                clear = has_cabin and (group in GLAZING[name] or (model == "daybreak-20" and group == "body"))
            else:
                clear = has_liner and group in GLAZING.get(name, ())
            on_wheel = name == "Tire" and group in ("wheel0", "wheel1", "wheel2", "wheel3")
            key = index, clear, on_wheel
            if key not in authored:
                finish = deepcopy(source)
                opacity(finish, clear)
                set_finish(finish, texture, on_wheel)
                authored[key] = len(materials)
                materials.append(finish)
            primitive["material"] = authored[key]
            if on_wheel:
                repaired_wheels += repair_tire_uv(writer, primitive)
    return repaired_wheels
