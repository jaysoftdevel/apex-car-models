"""Export the fitted A90 from Blender to Apex Relay's three-LOD vehicle format."""

from collections import defaultdict
from math import atan, cos, pi, sin
from pathlib import Path
import sys

import bpy
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from export_gtr import BATCH_TRIANGLES, atlas, extract, source_positions
from export_mustang import Glb
from export_nsx import append_batch
from prepare_supra import RIDE, TACH_RADIUS, TACH_U, TACH_V, screen_coordinates, speed_rectangles


CORNERS = ("Ft.R", "Ft.L", "Bk.R", "Bk.L")
WIDTH = (.255, .275)
RADIUS = (.33055, .33755)
ATTACHMENTS = {
    "MKV.Hood": "hood_trim", "MKV.Wing": "wing", "MKV.Tailgate": "rear_deck",
    "MKV.Badge": "rear_deck", "MKV.Bumper.Ft": "bumper_front",
    "MKV.Splitter": "bumper_front", "MKV.Bumper.Bk": "bumper_rear",
    "MKV.Exhaust": "bumper_rear", "MKV.Windshield": "windshield", "MKV.Steer": "steering",
}
LOD_RATIOS = {
    "body": (.40, .131, .043), "lamps": (.89, .36, .116),
    "cabin": (.53, .181, .055), "wheel": (.38, .129, .043),
    "panels": (1., .17, .055),
}
CABIN = {"MKV.Dash", "MKV.Seat.L", "MKV.Seat.R", "MKV.Steer"}
PAINTED_PANELS = {
    "MKV.Body", "MKV.Hood", "MKV.Door.L", "MKV.Door.R", "MKV.Tailgate",
    "MKV.Bumper.Ft", "MKV.Bumper.Bk",
}
SOURCE = {
    "MKV.Paint": "Paint", "MKV.BlackMatt": "Matte trim", "MKV.BlackGloss": "Coated trim",
    "MKV.GrayChrome": "Gunmetal", "MKV.Chrome": "Chrome", "MKV.Metallic": "Brushed alloy",
    "MKV.RedGloss": "Red trim", "MKV.Brake.Caliper": "Caliper", "MKV.BrakeDisc": "Brake steel",
    "MKV.Tire": "Tire", "MKV.CarbonFiber": "Carbon weave", "MKV.Alcantara": "Alcantara",
    "MKV.Carpet": "Carpet", "MKV.Leather": "Interior leather", "MKV.Badges": "Interior markings",
    "MKV.Cluster": "Instrument face", "MKV.Screen": "Climate display",
    "MKV.Monitor": "Navigation screen", "MKV.Window": "Window",
    "MKV.Headlight": "Head reflector", "MKV.Runninglight": "Daytime ring",
    "MKV.HeadlightGlass": "Head lens", "MKV.YellowGlass": "Amber reflector",
    "MKV.Signal.L": "Amber reflector", "MKV.Signal.R": "Amber reflector",
    "MKV.TaillightGlass": "Tail glass", "pickup_taillightglass_lowhighbeam_R": "Tail glass",
    "MKV.Taillight": "Tail lens", "MKV.BrakeLight": "Stop lens", "MKV.Reverselight": "Reverse lens",
}
# Linear base color, roughness, metallic.
MATERIALS = {
    "Paint": ((1., 1., 1.), .265, .46),
    "Matte trim": ((.034, .038, .044), .594, .12),
    "Coated trim": ((.030, .034, .041), .267, .39),
    "Gunmetal": ((.115, .127, .144), .298, .78),
    "Chrome": ((.71, .76, .81), .152, .94),
    "Brushed alloy": ((.45, .48, .54), .341, .83),
    "Red trim": ((.42, .016, .023), .32, .38),
    "Satin badge": ((.16, .18, .202), .24, .81),
    "Caliper": ((.48, .018, .024), .311, .39),
    "Brake steel": ((.44, .47, .51), .358, .83),
    "Tire": ((.048, .052, .057), .854, .025),
    "Wheel spokes": ((.087, .096, .112), .286, .72),
    "Carbon weave": ((.84, .89, .94), .35, .39),
    "Alcantara": ((.93, .97, 1.), .82, .02),
    "Carpet": ((.89, .95, 1.), .92, .0),
    "Interior leather": ((.055, .061, .069), .532, .04),
    "Interior markings": ((1., 1., 1.), .533, .02),
    "Instrument face": ((1., 1., 1.), .291, .04),
    "Climate display": ((1., 1., 1.), .361, .04),
    "Navigation screen": ((1., 1., 1.), .342, .04),
    "Instrument digits": ((.60, .82, .92), .39, .03),
    "Instrument needle": ((.80, .063, .034), .35, .04),
    "Window": ((.34, .41, .47), .108, .0),
    "Mirror": ((.65, .71, .79), .093, .92),
    "Head reflector": ((.74, .82, .91), .238, .47),
    "Daytime ring": ((.73, .81, .91), .203, .15),
    "Head lens": ((.78, .85, .92), .092, .0),
    "Amber reflector": ((.57, .197, .020), .247, .18),
    "Tail glass": ((.50, .019, .011), .144, .0),
    "Tail lens": ((.62, .025, .014), .217, .13),
    "Stop lens": ((.61, .016, .010), .223, .11),
    "Reverse lens": ((.62, .69, .76), .237, .18),
}
BASE_MAPS = {
    "Carbon weave": "Supra carbon color", "Alcantara": "Supra Alcantara color",
    "Carpet": "Supra carpet color", "Interior markings": "Supra control markings",
    "Instrument face": "Supra instrument face", "Climate display": "Supra climate display",
    "Navigation screen": "Supra navigation screen",
}
NORMAL_MAPS = {
    "Tire": ("Supra tire grain", .67), "Carbon weave": ("Supra carbon normal", .49),
    "Alcantara": ("Supra Alcantara normal", .64), "Carpet": ("Supra Alcantara normal", .41),
    "Interior leather": ("Supra leather normal", .62),
}
COATS = {"Paint": (.97, .147), "Coated trim": (.71, .208), "Carbon weave": (.91, .158),
         "Wheel spokes": (.69, .202)}
TRANSMISSION = {"Window": .91, "Head lens": .88, "Tail glass": .79}
DISPLAYS = {"Instrument face", "Climate display", "Navigation screen"}


def materials(glb):
    glb.document["extensionsUsed"] = [
        "KHR_materials_clearcoat", "KHR_materials_ior", "KHR_materials_transmission",
    ]
    names = set(BASE_MAPS.values()) | {name for name, strength in NORMAL_MAPS.values()}
    textures = {name: atlas(glb, name) for name in sorted(names)}
    indices = {}
    for name, (color, roughness, metallic) in MATERIALS.items():
        pbr = {"baseColorFactor": [*color, 1.], "roughnessFactor": roughness, "metallicFactor": metallic}
        material = {"name": name, "pbrMetallicRoughness": pbr}
        if name in BASE_MAPS:
            pbr["baseColorTexture"] = textures[BASE_MAPS[name]]
        if name in NORMAL_MAPS:
            texture, strength = NORMAL_MAPS[name]
            material["normalTexture"] = {**textures[texture], "scale": strength}
        if name == "Interior markings":
            material.update(alphaMode="MASK", alphaCutoff=.41, doubleSided=True)
        if name in DISPLAYS:
            material["emissiveTexture"] = textures[BASE_MAPS[name]]
            material["emissiveFactor"] = [.80, .80, .80]
        if name in {"Instrument digits", "Instrument needle"}:
            material["emissiveFactor"] = [c*.84 for c in color]
        if name in COATS:
            strength, rough = COATS[name]
            material["extensions"] = {"KHR_materials_clearcoat":
                                      {"clearcoatFactor": strength, "clearcoatRoughnessFactor": rough}}
        if name in TRANSMISSION:
            material["doubleSided"] = True
            material["extensions"] = {
                "KHR_materials_transmission": {"transmissionFactor": TRANSMISSION[name]},
                "KHR_materials_ior": {"ior": 1.51},
            }
        indices[name] = len(glb.document["materials"])
        glb.document["materials"].append(material)
    return indices


def body_coords(points):
    x, y, z = points.T
    return np.column_stack((x, z-RIDE, -y)), np.ones_like(points)


def wheel_coords(points, center, scales):
    return ((points-center)[:, [0, 2, 1]]*scales*(1., 1., -1.), np.broadcast_to(scales, points.shape))


def tire_uv(triangles):
    x, y, z = np.moveaxis(triangles[:, :, :3], 2, 0)
    u = np.arctan2(y, z)/(2.*pi)+.5
    seam = np.ptp(u, axis=1) > .5
    u += seam[:, None] & (u < .5)
    triangles[:, :, 6] = 4.*u
    triangles[:, :, 7] = 3.8*x + 1.65*np.hypot(y, z)


def routing(name, source, corner):
    material = SOURCE[source]
    if corner is not None:
        if source == "MKV.BlackGloss":
            material = "Wheel spokes"
        return ("brake" if name.startswith("MKV.WheelBrake.") else "wheel")+str(corner), material
    side = "pos" if name.endswith(".L") else "neg"
    if name.startswith("MKV.Headlight"):
        return "headlamp_"+side, material
    if name.startswith("MKV.Taillight"):
        return "taillamp_"+side, material
    if name.startswith(("MKV.Doorglass.", "MKV.Quarterglass.")):
        return "window_side_"+side, material
    if name == "MKV.Backlight":
        return ("window_rear" if source == "MKV.Window" else "rear_deck"), material
    if name == "MKV.Badge":
        material = "Satin badge"
    if name in CABIN and name != "MKV.Steer":
        return "cabin", material
    return ATTACHMENTS.get(name, "body"), material


def collect(data, obj, lod, transform, corner=None):
    if corner is not None:
        kind = "wheel"
    elif obj.name in CABIN:
        kind = "cabin"
    elif obj.name in PAINTED_PANELS:
        kind = "panels"
    elif obj.name.startswith(("MKV.Headlight", "MKV.Taillight")) or obj.name == "MKV.Badge":
        kind = "lamps"
    else:
        kind = "body"
    ratio = LOD_RATIOS[kind][lod]
    if len(obj.data.polygons) < 1400:
        ratio = max(ratio, (1., .57, .25)[lod])
    keys = {i: routing(obj.name, m.name, corner) for i, m in enumerate(obj.data.materials) if m}
    mirrored = obj.matrix_world.to_3x3().determinant() < 0.
    for (group, material), arrays in extract(obj, ratio, transform, keys.__getitem__).items():
        for array in arrays:
            triangles = array.reshape(-1, 3, 8)
            if mirrored:
                triangles = triangles[:, [0, 2, 1]]
            if material == "Tire":
                tire_uv(triangles)
            if obj.name == "MKV.Bumper.Bk" and material == "Reverse lens":
                left = triangles[:, :, 0].mean(axis=1) < 0.
                for side, mask in (("neg", left), ("pos", ~left)):
                    if mask.any():
                        data["taillamp_"+side, material].append(triangles[mask].reshape(-1, 8))
                continue
            if obj.name in {"MKV.Door.L", "MKV.Door.R"}:
                x, y, z = triangles[:, :, :3].mean(axis=1).T
                mirror = (abs(x) > .850) & (y > .335) & (z > -.06) & (z < .36)
                side = "pos" if obj.name.endswith(".L") else "neg"
                if mirror.any():
                    finish = "Mirror" if material == "Chrome" else material
                    data["mirror_"+side, finish].append(triangles[mirror].reshape(-1, 8))
                    triangles = triangles[~mirror]
            if len(triangles):
                data[group, material].append(triangles.reshape(-1, 8))


def panel_quad(points):
    points = np.float32(points)
    normal = np.cross(points[1]-points[0], points[2]-points[0])
    normal /= np.linalg.norm(normal)
    points = points[[0, 1, 2, 0, 2, 3]]
    return np.column_stack((points, np.tile(normal, (6, 1)), np.zeros((6, 2), dtype=np.float32)))


def instrument_geometry(data, scene):
    # Emit the segment order used by the runtime digit masks (a to g).
    for digit in range(3):
        rectangles = list(speed_rectangles(digit))
        for segment, index in enumerate((2, 6, 5, 0, 3, 4, 1)):
            u1, v1, u2, v2 = rectangles[index]
            corners = [screen_coordinates(scene, u, v, .0028) for u, v in
                       ((u1, v1), (u2, v1), (u2, v2), (u1, v2))]
            positions, _ = body_coords(np.float32(corners))
            data[f"speed_{digit}{segment}", "Instrument digits"].append(panel_quad(positions))
    outline = ((-.0011, -.00125, 0.), (-.0011, .00125, 0.),
               (TACH_RADIUS, .00050, 0.), (TACH_RADIUS, -.00050, 0.))
    data["tachometer", "Instrument needle"].append(panel_quad(outline))


def steering_frame():
    wheel = bpy.data.objects["MKV.Steer"]
    pivot, _ = body_coords(np.float32([wheel.matrix_world.translation]))
    points, _ = body_coords(source_positions(wheel, wheel.data))
    points -= pivot
    rim = points[np.hypot(points[:, 0], points[:, 1]) > .168]
    height, depth = rim[:, 1:].T
    slope = np.linalg.lstsq(np.column_stack((height, np.ones(len(rim)))), depth, rcond=None)[0][0]
    pitch = atan(float(slope))
    c, s = cos(pitch), sin(pitch)
    inverse = np.float32(((1., 0., 0.), (0., c, -s), (0., s, c)))
    return pivot[0], pitch, inverse


def export(path):
    scene = bpy.context.scene
    rig = []
    for index, suffix in enumerate(CORNERS):
        wheel = bpy.data.objects["MKV.Wheel."+suffix]
        brake = bpy.data.objects["MKV.WheelBrake."+suffix]
        points = source_positions(wheel, wheel.data)
        lo, hi = points.min(0), points.max(0)
        width, length, height = hi-lo
        axle = index//2
        scale = np.float32((WIDTH[axle]/width, 2.*RADIUS[axle]/height, 2.*RADIUS[axle]/length))
        rig.append((wheel, brake, (lo+hi)*.5, scale))
    wheels = {obj for wheel, brake, center, scale in rig for obj in (wheel, brake)}
    chassis = [obj for obj in scene.objects if obj.type == "MESH" and obj not in wheels
               and not obj.get("preview_only")]
    steering, steering_pitch, inverse_steering = steering_frame()
    tach, _ = body_coords(np.float32([screen_coordinates(scene, TACH_U, TACH_V, .0045)]))
    tach_pitch = atan(-scene["supra_cluster_plane"][1])
    glb = Glb()
    ids = materials(glb)
    for lod in range(3):
        data = defaultdict(list)
        for obj in sorted(chassis, key=lambda mesh: mesh.name):
            collect(data, obj, lod, body_coords)
        for corner, (wheel, brake, center, scale) in enumerate(rig):
            for part in (wheel, brake):
                collect(data, part, lod, lambda points: wheel_coords(points, center, scale), corner)
        if lod < 2:
            instrument_geometry(data, scene)

        groups = defaultdict(list)
        count = 0
        for (group, material), arrays in sorted(data.items()):
            vertices = np.concatenate(arrays)
            triangles = vertices.reshape(-1, 3, 8)
            normals = np.cross(triangles[:, 1, :3]-triangles[:, 0, :3],
                               triangles[:, 2, :3]-triangles[:, 0, :3])
            inverted = np.einsum("ij,ij->i", normals, triangles[:, :, 3:6].mean(1)) < 0.
            if inverted.any():
                replacement = normals[inverted]
                replacement /= np.linalg.norm(replacement, axis=1, keepdims=True)
                triangles[inverted, :, 3:6] = replacement[:, None, :]
            if group == "steering":
                vertices[:, :3] = (vertices[:, :3]-steering) @ inverse_steering
                vertices[:, 3:6] = vertices[:, 3:6] @ inverse_steering
            for start in range(0, len(vertices), 3*BATCH_TRIANGLES):
                groups[group].append(append_batch(glb, vertices[start:start+3*BATCH_TRIANGLES], ids[material]))
            count += len(vertices)//3
        pivots = {"steering": steering.tolist(), "tachometer": tach[0].tolist()}
        pitches = {"steering": steering_pitch, "tachometer": tach_pitch}
        for group, primitives in groups.items():
            glb.mesh(f"LOD{lod}/{group}", primitives, pivots.get(group))
            if group in pitches:
                pitch = pitches[group]
                glb.document["nodes"][-1]["rotation"] = [sin(pitch/2.), 0., 0., cos(pitch/2.)]
        print(f"GR Supra LOD{lod}: {count:,} triangles in {len(groups)} groups", flush=True)
    glb.save(path)
    print(f"Saved {path.name} ({path.stat().st_size/2**20:.1f} MiB)")


if __name__ == "__main__":
    export(Path(sys.argv[sys.argv.index("--")+1]).resolve())
