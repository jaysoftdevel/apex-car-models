"""Export the supplied Mustang scene into Apex Relay's rigid runtime GLB.

Run with Blender 4.3 or later:
  blender -b Mustang.blend --factory-startup --disable-autoexec \
    --python-exit-code 1 --python apex-car-models/tools/export_mustang.py -- car-assets/assets/vehicles/mustang-boss-302.glb

Keep the source archive's Textures directory beside Mustang.blend.
"""
from array import array
from collections import defaultdict
from math import cos, pi, sin, tau
from pathlib import Path
import json
import struct
import sys
import zlib

import bpy
import numpy as np
from mathutils import Vector


# 1969 Boss 302. These dimensions also drive the wheel mounts in vehicle.cpp.
LENGTH = 4.75996
FRONT_OVERHANG = .98806
WHEELBASE = 2.7432
TRACK = 1.5113
ROOF = 1.28016
RIDE = .540
RADIUS = .333
SOURCE_TREAD = 2.219884
SOURCE_FLOOR = -.361135
SOURCE_ROOF = 1.61818
SOURCE_NOSE = 3.0019
SOURCE_TAIL = -4.0858

MATERIALS = {
    # Linear base color, roughness, metallic.
    "Paint stripes": ((1, 1, 1), .25, .10),
    "Paint": ((1, 1, 1), .24, .10),
    "Trim": ((.022, .023, .025), .53, 0),
    "Textured trim": ((.036, .037, .039), .67, 0),
    "Chrome": ((.72, .75, .77), .19, .94),
    "Polished chrome": ((.85, .86, .86), .12, .98),
    "Black": ((.011, .012, .015), .78, 0),
    "Exhaust steel": ((.36, .34, .31), .36, .85),
    "Grille": ((.037, .040, .044), .40, .37),
    "Brake steel": ((.29, .30, .32), .36, .86),
    "Caliper": ((.14, .15, .16), .56, .42),
    "Wheel spokes": ((.17, .18, .19), .28, .82),
    "Wheel lips": ((.67, .69, .71), .17, .93),
    "Tire": ((.022, .023, .024), .86, 0),
    "Tail lens": ((.38, .011, .006), .24, .07),
    "Head reflector": ((.70, .69, .64), .19, .64),
    "Head lens": ((.61, .68, .69), .17, 0),
    "Amber lens": ((.60, .22, .016), .27, .05),
    "Reverse lens": ((.55, .54, .48), .30, .30),
    "Window": ((.16, .225, .24), .12, 0),
    "Vinyl": ((.045, .041, .039), .63, 0),
    "Seat piping": ((.091, .083, .071), .67, 0),
    "Cabin steel": ((.33, .34, .35), .29, .87),
    "Gauge face": ((.018, .020, .020), .58, 0),
    "Gauge ticks": ((.63, .63, .49), .46, 0),
    "Gauge needles": ((.83, .20, .058), .46, 0),
    "Steering rim": ((.095, .064, .035), .42, .03),
}
SOURCE_MATERIALS = {
    "M_Paintjob1": "Paint stripes", "M_PaintJob2": "Paint",
    "M_BlackTrim": "Trim", "M_BlackTrimTextured": "Textured trim",
    "M_ChromeTrim": "Chrome", "M_ChromeTrim2": "Polished chrome",
    "M_Mirror1": "Polished chrome", "M_dark": "Black", "M_Exhaust": "Exhaust steel",
    "M_GrillTrim": "Grille", "M_GrillTrim2": "Black", "M_GrillTrim3": "Grille",
    "M_BrakePad1": "Brake steel", "M_BrakePad2": "Caliper", "M_Rim1": "Wheel spokes",
    "M_Rim2": "Wheel lips", "M_Tire1": "Tire", "M_Tailight1": "Tail lens",
    "M_Tailight2": "Tail lens", "M_HeadLight1": "Head reflector", "M_HeadLight2": "Head lens",
    "M_TurnSignalLight1": "Amber lens", "M_Glass1": "Window", "M_WindShield": "Window",
}


def png(pixels):
    """Write an RGB or RGBA PNG with rows in glTF UV order."""
    height, width, channels = pixels.shape
    color_type = {3: 2, 4: 6}[channels]

    def chunk(tag, data):
        return struct.pack(">I", len(data)) + tag + data + struct.pack(">I", zlib.crc32(tag + data))

    rows = b"".join(b"\0" + row.tobytes() for row in pixels)
    return (b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", width, height, 8, color_type, 0, 0, 0))
            + chunk(b"IDAT", zlib.compress(rows, 9)) + chunk(b"IEND", b""))


class Glb:
    def __init__(self):
        self.binary = bytearray()
        self.document = {
            "asset": {"version": "2.0", "generator": "Apex Relay Blender vehicle export"},
            "scene": 0, "scenes": [{"nodes": []}], "nodes": [], "meshes": [],
            "buffers": [], "bufferViews": [], "accessors": [], "materials": [],
            "images": [], "textures": [], "extensionsUsed": [],
        }

    def view(self, data, target=None):
        self.binary.extend(bytes(-len(self.binary) % 4))
        index = len(self.document["bufferViews"])
        view = {"buffer": 0, "byteOffset": len(self.binary), "byteLength": len(data)}
        if target:
            view["target"] = target
        self.document["bufferViews"].append(view)
        self.binary.extend(data)
        return index

    def texture(self, data, mime, name):
        index = len(self.document["images"])
        self.document["images"].append({"name": name, "mimeType": mime, "bufferView": self.view(data)})
        self.document["textures"].append({"source": index})
        return {"index": index}

    def accessor(self, data, width, kind, bounds=False):
        is_indices = kind != 5126
        raw = np.asarray(data, dtype={5126: "<f4", 5123: "<u2", 5125: "<u4"}[kind])
        accessor = {
            "bufferView": self.view(raw.tobytes(), 34963 if is_indices else 34962),
            "count": raw.size // width, "componentType": kind,
            "type": {1: "SCALAR", 2: "VEC2", 3: "VEC3"}[width],
        }
        if bounds:
            coords = raw.reshape(-1, width)
            accessor["min"] = coords.min(axis=0).tolist()
            accessor["max"] = coords.max(axis=0).tolist()
        index = len(self.document["accessors"])
        self.document["accessors"].append(accessor)
        return index

    def mesh(self, name, primitives, translation=None):
        index = len(self.document["meshes"])
        self.document["meshes"].append({"primitives": primitives})
        node = {"name": name, "mesh": index}
        if translation is not None:
            node["translation"] = translation
        self.document["scenes"][0]["nodes"].append(len(self.document["nodes"]))
        self.document["nodes"].append(node)

    def save(self, path):
        self.binary.extend(bytes(-len(self.binary) % 4))
        self.document["buffers"].append({"byteLength": len(self.binary)})
        header = json.dumps(self.document, separators=(",", ":")).encode("utf-8")
        header += b" " * (-len(header) % 4)
        blob = bytearray(struct.pack("<4sII", b"glTF", 2, 28 + len(header) + len(self.binary)))
        blob += struct.pack("<I4s", len(header), b"JSON") + header
        blob += struct.pack("<I4s", len(self.binary), b"BIN\0") + self.binary
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(blob)


def make_materials(glb, textures):
    stripe = glb.texture((textures / "MustangBodyStripe1.png").read_bytes(), "image/png", "Boss 302 side and blackout mask")
    source = bpy.data.images.load(str(textures / "LightDisplacement.jpg"), check_existing=True)
    source.colorspace_settings.name = "Non-Color"
    width, height = source.size
    pixels = np.empty(width * height * 4, dtype=np.float32)
    source.pixels.foreach_get(pixels)
    flutes = pixels.reshape(height, width, 4)[::-1, :, :3].mean(axis=2)
    dy, dx = np.gradient(flutes)
    normals = np.stack((-dx * 1.55, dy * 1.55, np.ones_like(dx)), axis=2)
    normals /= np.linalg.norm(normals, axis=2, keepdims=True)
    lens = glb.texture(png(np.uint8(np.round((normals * .5 + .5) * 255))), "image/png", "Fluted lamp normal")
    glb.document["extensionsUsed"] = ["KHR_materials_clearcoat", "KHR_materials_ior", "KHR_materials_transmission"]
    for name, (color, roughness, metallic) in MATERIALS.items():
        pbr = {"baseColorFactor": [*color, 1], "roughnessFactor": roughness, "metallicFactor": metallic}
        material = {"name": name, "pbrMetallicRoughness": pbr}
        if name == "Paint stripes":
            pbr["baseColorTexture"] = stripe
        if name.startswith("Paint"):
            material["extensions"] = {"KHR_materials_clearcoat": {"clearcoatFactor": .94, "clearcoatRoughnessFactor": .13}}
        if name in {"Head lens", "Tail lens", "Amber lens"}:
            material["normalTexture"] = {**lens, "scale": .85 if name == "Head lens" else .45}
        if name in {"Head lens", "Window"}:
            material["doubleSided"] = True
            material["extensions"] = {
                "KHR_materials_transmission": {"transmissionFactor": .56 if name == "Head lens" else .91},
                "KHR_materials_ior": {"ior": 1.52},
            }
        glb.document["materials"].append(material)


class Primitive:
    def __init__(self):
        self.positions = array("f")
        self.normals = array("f")
        self.uv = array("f")
        self.indices = array("I")

    def add(self, position, normal, uv):
        index = len(self.positions) // 3
        self.positions.extend(position)
        self.normals.extend(normal)
        self.uv.extend(uv)
        return index

    def append(self, glb, material):
        index_type = 5123 if len(self.positions) // 3 <= 65536 else 5125
        return {
            "indices": glb.accessor(self.indices, 1, index_type),
            "material": material,
            "attributes": {"POSITION": glb.accessor(self.positions, 3, 5126, True),
                           "NORMAL": glb.accessor(self.normals, 3, 5126),
                           "TEXCOORD_0": glb.accessor(self.uv, 2, 5126)},
        }


class Mustang:
    def __init__(self, source):
        self.source = source
        fl = source["M_WheelFLTire"].matrix_world.translation
        br = source["M_WheelBRTire"].matrix_world.translation
        self.front, self.rear = fl.x, br.x
        self.lateral_center = (fl.y + br.y) * .5
        self.front_scale = FRONT_OVERHANG / (SOURCE_NOSE - self.front)
        self.rear_scale = (LENGTH - WHEELBASE - FRONT_OVERHANG) / (self.rear - SOURCE_TAIL)
        self.wheelbase_scale = WHEELBASE / (self.front - self.rear)
        self.width_scale = TRACK / SOURCE_TREAD
        self.height_scale = ROOF / (SOURCE_ROOF - SOURCE_FLOOR)
        self.pivots = {}
        for index, suffix in enumerate(("FR", "FL", "BR", "BL")):
            pivot = source["M_Wheel" + suffix + "Tire"].matrix_world.translation.copy()
            self.pivots[suffix] = (
                pivot, ((1 if index % 2 else -1) * TRACK * .5, RADIUS - RIDE,
                        LENGTH * .5 - FRONT_OVERHANG - (WHEELBASE if index >= 2 else 0)), index)

    def body_point(self, p):
        axle_front = LENGTH * .5 - FRONT_OVERHANG
        if p.x > self.front:
            z, scale = axle_front + self.front_scale * (p.x - self.front), self.front_scale
        elif p.x < self.rear:
            z, scale = axle_front - WHEELBASE + self.rear_scale * (p.x - self.rear), self.rear_scale
        else:
            z, scale = axle_front + self.wheelbase_scale * (p.x - self.front), self.wheelbase_scale
        return ((p.y - self.lateral_center) * self.width_scale, (p.z - SOURCE_FLOOR) * self.height_scale - RIDE, z), scale

    def collect(self, obj, depsgraph, groups):
        evaluated = obj.evaluated_get(depsgraph)
        mesh = evaluated.to_mesh()
        mesh.calc_loop_triangles()
        world = evaluated.matrix_world
        normal_matrix = world.to_3x3().inverted_safe().transposed()
        negative_scale = world.to_3x3().determinant() < 0
        points = [world @ v.co for v in mesh.vertices]
        uvs = mesh.uv_layers.active
        name = obj.name
        wheel = self.pivots.get(name[7:9]) if name.startswith("M_Wheel") else None
        if wheel:
            base_group = ("brake" if name.lower().endswith("brakepad") else "wheel") + str(wheel[2])
        else:
            base_group = {"M_FrontBumper": "bumper_front", "M_BackBumper": "bumper_rear",
                          "M_BackBumperSupport": "bumper_rear", "M_Windshield": "windshield",
                          "M_BackWindow": "window_rear"}.get(name, "body")
            if name.startswith("M_Spoiler"):
                base_group = "wing"
            elif name.startswith(("M_Intake", "M_HoodClips")):
                base_group = "hood_trim"
            elif name.startswith(("M_FrontLights", "M_FrontLightBulbs", "M_FrontSmallLights")):
                base_group = "headlamp"
            elif name.startswith(("M_BackLights", "M_BackLightGlass", "M_BackSideLight")):
                base_group = "taillamp"
            elif name.startswith("M_SideWindows"):
                base_group = "window_side"
            elif name == "M_Mirrors":
                base_group = "mirror"
        cache = defaultdict(dict)
        for tri in mesh.loop_triangles:
            material = SOURCE_MATERIALS[mesh.materials[tri.material_index].name]
            group = base_group
            if group in {"headlamp", "taillamp", "window_side", "mirror"}:
                center = sum(points[v].y for v in tri.vertices) / 3
                group += "_pos" if center > self.lateral_center else "_neg"
            # The rear panel itself contains a second mesh for the lamp faces.
            if name == "M_BackPanel" and material == "Tail lens":
                center = sum(points[v].y for v in tri.vertices) / 3
                group = "taillamp_pos" if center > self.lateral_center else "taillamp_neg"
            primitive = groups[group][material]
            corners = tuple(reversed(tri.loops)) if negative_scale else tri.loops
            triangle_indices = []
            for loop_index in corners:
                loop = mesh.loops[loop_index]
                normal = normal_matrix @ mesh.corner_normals[loop_index].vector
                uv = (uvs.data[loop_index].uv.x, 1 - uvs.data[loop_index].uv.y) if uvs else (0, 0)
                cache_key = (loop.vertex_index, tuple(round(x, 6) for x in normal), uv)
                index = cache[(group, material)].get(cache_key)
                if index is None:
                    point = points[loop.vertex_index]
                    if wheel:
                        # Keep rotational geometry circular and centered on the measured hub.
                        radial = RADIUS / (wheel[0].z - SOURCE_FLOOR)
                        p = point - wheel[0]
                        position = (p.y * self.width_scale, p.z * radial, p.x * radial)
                        y_scale = z_scale = radial
                    else:
                        position, z_scale = self.body_point(point)
                        y_scale = self.height_scale
                    normal = Vector((normal.y / self.width_scale, normal.z / y_scale, normal.x / z_scale)).normalized()
                    index = primitive.add(position, normal, uv)
                    cache[(group, material)][cache_key] = index
                triangle_indices.append(index)
            if len(set(triangle_indices)) == 3:
                primitive.indices.extend(triangle_indices)
        evaluated.to_mesh_clear()


class Cabin:
    """Cabin trim fitted to the supplied roof and glazing, in engine metres."""

    def __init__(self, groups, detail):
        self.groups = groups
        self.detail = detail

    def box(self, name, position, size, bevel=.015, tilt=0, group="cabin", rotation=0):
        # Blender coordinates for the fitted interior correspond directly to
        # engine X/Y/Z here. The geometry is exported in that basis.
        bpy.ops.mesh.primitive_cube_add(size=1, location=position)
        obj = bpy.context.object
        obj.scale = size
        bpy.ops.object.transform_apply(location=False, rotation=False, scale=True)
        obj.rotation_euler.x = tilt
        obj.rotation_euler.z = rotation
        if bevel:
            modifier = obj.modifiers.new("Trim edge", "BEVEL")
            modifier.width, modifier.segments = bevel, self.detail
        self.collect(name, obj, group)

    def cylinder(self, name, position, radius, depth, axis="z"):
        bpy.ops.mesh.primitive_cylinder_add(vertices=self.detail * 12 + 8, radius=radius, depth=depth, location=position)
        obj = bpy.context.object
        if axis == "y":
            obj.rotation_euler.x = pi / 2
        self.collect(name, obj)

    def rim(self, position, radius, grip):
        bpy.ops.mesh.primitive_torus_add(major_segments=80, minor_segments=24,
                                         major_radius=radius, minor_radius=grip, location=position)
        obj = bpy.context.object
        for polygon in obj.data.polygons:
            polygon.use_smooth = True
        self.collect("Steering rim", obj, "steering")

    def gauge(self, x, y, radius, name=None):
        self.cylinder("Cabin steel", (x, y, .343), radius, .023)
        self.cylinder("Gauge face", (x, y, .326), radius * .886, .017)
        for tick in range(25 if name else 13):
            subdivisions = 24 if name else 12
            angle = pi * (-.25 + 1.5 * tick / subdivisions)
            length = .010 if tick % 4 == 0 else .0045
            if not name:
                length *= .65
            self.box("Gauge ticks", (x + cos(angle) * radius * .75, y + sin(angle) * radius * .75, .315),
                     (length, .0018, .002), 0, rotation=angle)
        if name:
            self.box("Gauge needles", (radius * .276, 0, 0), (radius * .86, .0029, .004),
                     .0008, group=name)
            self.cylinder("Cabin steel", (x, y, .309), .006, .004)
        else:
            self.box("Gauge needles", (x - radius * .20, y - radius * .12, .312),
                     (radius * .50, .002, .003), 0, rotation=.45)

    def collect(self, name, obj, group="cabin"):
        depsgraph = bpy.context.evaluated_depsgraph_get()
        evaluated = obj.evaluated_get(depsgraph)
        mesh = evaluated.to_mesh()
        mesh.calc_loop_triangles()
        primitive = self.groups[group][name]
        normal_basis = evaluated.matrix_world.to_3x3()
        cache = {}
        for tri in mesh.loop_triangles:
            for index in tri.loops:
                loop = mesh.loops[index]
                normal = normal_basis @ mesh.corner_normals[index].vector
                vertex = mesh.vertices[loop.vertex_index]
                key = (vertex.index, tuple(normal))
                if key not in cache:
                    cache[key] = primitive.add(evaluated.matrix_world @ vertex.co, normal.normalized(), (0, 0))
                primitive.indices.append(cache[key])
        evaluated.to_mesh_clear()
        bpy.data.objects.remove(obj, do_unlink=True)

    def build(self):
        self.box("Black", (0, -.300, -.40), (1.51, .050, 2.14), .022)
        self.box("Vinyl", (0, .315, .575), (1.53, .163, .32), .048)
        self.box("Vinyl", (0, .208, .604), (1.44, .10, .22), .030)
        self.box("Black", (0, -.012, .77), (1.42, .57, .025))
        self.box("Black", (0, .12, -1.60), (1.34, .54, .12))
        self.box("Vinyl", (0, .354, -1.35), (1.34, .055, .39), .023)
        self.box("Vinyl", (0, -.012, -.31), (.206, .146, 1.16), .035)
        self.box("Vinyl", (0, -.104, -1.154), (1.29, .156, .48), .063)
        self.box("Vinyl", (0, .016, -1.338), (1.25, .27, .147), .045, .20)
        for side in (-1, 1):
            rear = "taillamp_neg" if side < 0 else "taillamp_pos"
            self.box("Chrome", (side * .594, -.163, -2.275), (.124, .052, .024), .012, group=rear)
            self.box("Reverse lens", (side * .594, -.163, -2.291), (.097, .032, .014), .008, group=rear)
            x = .356 * side
            self.box("Vinyl", (x, -.133, -.285), (.451, .155, .51), .059)
            self.box("Vinyl", (x, .045, -.488), (.443, .42, .139), .067, .20)
            self.box("Vinyl", (x, .283, -.529), (.263, .114, .14), .048, .17)
            self.box("Vinyl", (.740 * side, .044, -.325), (.079, .521, 1.42), .035)
            self.box("Vinyl", (.683 * side, .111, -.198), (.108, .061, .473), .024)
            if self.detail > 1:
                self.box("Cabin steel", (.697 * side, .230, -.172), (.027, .022, .175), .006)
                for offset in (-.071, 0, .071):
                    self.box("Seat piping", (x + offset, -.052, -.277), (.006, .007, .331), .003)
                    self.box("Seat piping", (x + offset, .051, -.417), (.006, .265, .006), .002, .20)

        if self.detail == 1:
            return

        self.box("Cabin steel", (0, .263, .425), (1.39, .012, .023), .004)
        self.box("Black", (.332, .316, .393), (.60, .181, .094), .034)
        self.gauge(.481, .333, .081, "speedometer")
        self.gauge(.290, .333, .080, "tachometer")
        self.gauge(.150, .314, .046)
        self.gauge(.602, .307, .040)
        self.box("Gauge face", (-.381, .264, .421), (.479, .067, .036), .010)
        self.box("Cabin steel", (0, .213, .432), (.188, .077, .035), .006)
        self.box("Gauge face", (0, .214, .410), (.167, .060, .018), .006)
        self.box("Gauge ticks", (0, .217, .400), (.094, .012, .004), .002)
        for side in (-1, 1):
            self.cylinder("Cabin steel", (.067 * side, .197, .393), .014, .022)
            for i in range(5):
                self.box("Black", (side * .112, .276 + .009 * i, .481), (.112, .003, .012), 0)
        self.box("Black", (0, .063, .056), (.135, .040, .135), .014)
        self.cylinder("Cabin steel", (0, .137, .055), .013, .145, "y")
        self.cylinder("Black", (0, .216, .055), .031, .035, "y")
        for x in (.270, .360, .455):
            self.box("Trim", (x, -.186, .571), (.051, .067, .018), .006, -.20)
        self.box("Black", (0, .625, .220), (.188, .059, .037), .011)
        self.box("Polished chrome", (0, .625, .198), (.169, .045, .006), .004)
        self.rim((0, 0, 0), .179, .019)
        for spoke in range(3):
            angle = tau * spoke / 3 - pi / 2
            bpy.ops.mesh.primitive_cube_add(size=1, location=(.087 * cos(angle), .087 * sin(angle), .009))
            obj = bpy.context.object
            obj.scale = (.154, .026, .019)
            obj.rotation_euler.z = angle
            self.collect("Cabin steel", obj, "steering")
        bpy.ops.mesh.primitive_cylinder_add(vertices=24, radius=.044, depth=.033, location=(0, 0, -.004))
        self.collect("Black", bpy.context.object, "steering")


def export(path):
    source = {obj.name: obj for obj in bpy.context.scene.objects if obj.type == "MESH" and obj.name.startswith("M_")}
    if "M_Body" not in source or any("M_Wheel" + name + "Tire" not in source for name in ("FL", "FR", "BL", "BR")):
        raise ValueError("Expected the supplied Mustang.blend scene")
    source_modifiers = [
        (m, min(m.levels, 1) if obj.name.startswith(("M_Wheel", "M_Intake")) else m.levels)
        for obj in source.values() for m in obj.modifiers if m.type == "SUBSURF"
    ]
    glb = Glb()
    mustang = Mustang(source)
    make_materials(glb, Path(bpy.data.filepath).parent / "Textures")
    material_ids = {name: index for index, name in enumerate(MATERIALS)}

    for lod in range(3):
        for modifier, level in source_modifiers:
            modifier.levels = max(0, level - lod)
            modifier.show_viewport = level > lod
        decimators = []
        # Retain curved sheet metal and lighting silhouettes. Molded tread,
        # brake internals and embossed lettering need less tessellation.
        for obj in source.values():
            name = obj.name
            fraction = 1.0
            if "Tire" in name:
                fraction = (.62, .18, .045)[lod]
            elif name.startswith("M_Wheel") and name[7:9] in mustang.pivots:
                fraction = (.74, .44, .15)[lod]
            elif any(term in name for term in ("Logo", "IntakeText", "FrontGrill", "LightBulbs")):
                fraction = (.64, .22, .06)[lod]
            elif not any(term in name for term in ("Window", "Windshield")):
                fraction = (1.0, .76, .46)[lod]
            if fraction < 1 and len(obj.data.polygons) > 3:
                modifier = obj.modifiers.new("Runtime LOD", "DECIMATE")
                modifier.ratio = fraction
                decimators.append((obj, modifier))
        groups = defaultdict(lambda: defaultdict(Primitive))
        depsgraph = bpy.context.evaluated_depsgraph_get()
        for name, obj in sorted(source.items()):
            if lod == 2 and name in {"M_FrontGrill", "M_GrillBar", "M_FrontLightBulbs1", "M_FrontLightBulbs3"}:
                continue
            if lod == 2 and any(term in name for term in ("DoorKeyHoles", "TrunkKeyHole", "GrillFan", "IntakeText",
                                                           "WindowClips", "HoodClips", "BumperSupport", "Axle")):
                continue
            mustang.collect(obj, depsgraph, groups)
        for obj, modifier in decimators:
            obj.modifiers.remove(modifier)
        Cabin(groups, (3, 1, 1)[lod]).build()
        triangles = 0
        for group, materials in sorted(groups.items()):
            primitives = [data.append(glb, material_ids[name]) for name, data in sorted(materials.items()) if data.indices]
            if not primitives:
                continue
            triangles += sum(len(data.indices) // 3 for data in materials.values())
            pivot = next((position for _, position, index in mustang.pivots.values()
                          if group in {f"wheel{index}", f"brake{index}"}), None)
            if group == "steering":
                pivot = (.365, .300, .098)
            elif group == "speedometer":
                pivot = (.481, .333, .310)
            elif group == "tachometer":
                pivot = (.290, .333, .310)
            glb.mesh(f"LOD{lod}/{group}", primitives, pivot)
        print(f"LOD {lod}: {triangles:,} triangles", flush=True)
    glb.save(path)
    print(f"{path}: {path.stat().st_size:,} bytes", flush=True)


if __name__ == "__main__":
    export(Path(sys.argv[sys.argv.index("--") + 1]).resolve())
