"""Extract the car collection from the supplied garage scene into a self-contained Blender file."""

import sys
from pathlib import Path

import bpy
from mathutils import Matrix, Vector
import numpy as np


MODEL = "Bugatti Chiron Super Sport 300+"


def points(obj):
    return np.array([obj.matrix_world @ vertex.co for vertex in obj.data.vertices])


def trees(roots):
    seen = set()
    while roots:
        tree = roots.pop()
        if tree is None or tree in seen:
            continue
        seen.add(tree)
        yield tree
        roots.extend(node.node_tree for node in tree.nodes if node.type == "GROUP")


def carbon_normal():
    original = bpy.data.images["Carbon_Fiber_001_basecolor.jpg"]
    width, height = original.size
    color = np.empty(width * height * 4, dtype=np.float32)
    original.pixels.foreach_get(color)
    luminance = np.mean(color.reshape(height, width, 4)[::4, ::4, :3], axis=2)
    dy, dx = np.gradient(luminance)
    normal = np.stack((-dx * .85, -dy * .85, np.ones_like(dx)), axis=2)
    normal /= np.linalg.norm(normal, axis=2, keepdims=True)
    return normal * .5 + .5


def fallback(image):
    name = image.name
    non_color = image.colorspace_settings.name == "Non-Color"
    if "carbon" in name.lower() and "normal" in name.lower():
        rgb = carbon_normal()
    else:
        values = (.5, .5, 1.) if any(word in name.lower() for word in ("normal", "nrml")) else (.5, .5, .5)
        if "_ao" in name.lower() or "opac" in name.lower():
            values = (1., 1., 1.)
        if "calliperzone_diff" in name.lower():
            values = (.10, .105, .11)
        rgb = np.broadcast_to(values, (32, 32, 3))
    height, width, _ = rgb.shape
    replacement = bpy.data.images.new("Packed " + Path(name).stem, width, height, alpha=False)
    replacement.colorspace_settings.name = "Non-Color" if non_color else "sRGB"
    rgba = np.ones((height, width, 4), dtype=np.float32)
    rgba[:, :, :3] = rgb
    replacement.pixels.foreach_set(rgba.ravel())
    replacement.pack()
    replacement.filepath_raw = "//textures/" + replacement.name + ".png"
    replacement["replaces"] = name
    return replacement


def isolate(destination):
    scene = bpy.context.scene
    source = bpy.data.collections.get("car")
    if source is None or "Carbon1" not in source.objects or "Wheel_01_LF" not in source.objects:
        raise RuntimeError("The supplied scene has no recognizable Chiron car collection")
    keep = {obj for obj in source.all_objects if obj.name != "_CSB"}
    for obj in list(bpy.data.objects):
        if obj not in keep:
            bpy.data.objects.remove(obj, do_unlink=True)
    for collection in list(bpy.data.collections):
        if collection != source:
            bpy.data.collections.remove(collection, do_unlink=True)
    for other in list(bpy.data.scenes):
        if other != scene:
            bpy.data.scenes.remove(other)
    source.name = MODEL
    scene.name = MODEL

    tires = [points(bpy.data.objects[f"Wheel_01_{suffix}"]) for suffix in ("RF", "LF", "RR", "LR")]
    hubs = np.array([(vertices.min(axis=0) + vertices.max(axis=0)) / 2 for vertices in tires])
    floor = min(vertices[:, 2].min() for vertices in tires)
    front, rear = hubs[:2, 1].mean(), hubs[2:, 1].mean()
    fenders = points(bpy.data.objects["Carbon1"])
    origin = Vector((hubs[:, 0].mean(), (fenders[:, 1].max() + fenders[:, 1].min()) / 2, floor))
    scale = 2.711 / (rear - front)

    # Each side of the car already has its own caliper mesh.
    for left, right in (("CaliperLF", "CaliperRF"), ("CaliperLR", "CaliperRR")):
        lhs, rhs = bpy.data.objects[left], bpy.data.objects[right]
        if (points(lhs)[:, 0].mean() - origin.x) * (points(rhs)[:, 0].mean() - origin.x) < 0:
            for modifier in list(lhs.modifiers):
                if modifier.type == "MIRROR":
                    lhs.modifiers.remove(modifier)

    transform = Matrix.Scale(scale, 4) @ Matrix.Translation(-origin)
    for obj in keep:
        obj.matrix_world = transform @ obj.matrix_world
        obj.select_set(False)
    bpy.context.view_layer.update()

    materials = {slot.material for obj in keep for slot in obj.material_slots if slot.material}
    repaired = {}
    for tree in trees([m.node_tree for m in materials if m.use_nodes]):
        for node in list(tree.nodes):
            image = getattr(node, "image", None)
            if image is None:
                continue
            if not image.packed_file and image.size[0] == 0:
                if not any(output.is_linked for output in node.outputs):
                    tree.nodes.remove(node)
                    continue
                if image.name not in repaired:
                    repaired[image.name] = fallback(image)
                node.image = repaired[image.name]
            elif not image.packed_file:
                image.pack()
            else:
                node.image.filepath_raw = "//textures/" + node.image.name

    if scene.node_tree:
        scene.node_tree.nodes.clear()
    scene.use_nodes = False
    scene.camera = None
    scene.animation_data_clear()
    scene.world = bpy.data.worlds.new("Neutral world")
    scene.world.color = (.18, .18, .18)
    scene.unit_settings.system = "METRIC"
    scene.unit_settings.scale_length = 1.
    scene.render.film_transparent = True
    scene.render.filepath = "//"
    scene["model"] = MODEL
    scene["wheelbase_m"] = 2.711
    if repaired:
        scene["embedded_texture_replacements"] = ", ".join(sorted(repaired))
    for screen in bpy.data.screens:
        for area in screen.areas:
            if area.type == "VIEW_3D":
                space = area.spaces.active
                space.shading.type = "MATERIAL"
                space.overlay.show_overlays = False
                if space.region_3d:
                    space.region_3d.view_location = (0, 0, .56)
                    space.region_3d.view_rotation = Vector((4.3, 5.2, -1.65)).to_track_quat("-Z", "Y")
                    space.region_3d.view_distance = 7.5
                    space.region_3d.view_perspective = "PERSP"
    for group in (bpy.data.images, bpy.data.materials, bpy.data.worlds, bpy.data.lights,
                  bpy.data.cameras, bpy.data.node_groups, bpy.data.meshes, bpy.data.actions):
        for item in group:
            item.use_fake_user = False
    bpy.data.orphans_purge(do_local_ids=True, do_linked_ids=True, do_recursive=True)
    assert set(scene.objects) == keep and all(obj.type == "MESH" for obj in keep)
    assert all(image.packed_file for image in bpy.data.images if image.source != "VIEWER")
    bpy.context.preferences.filepaths.save_version = 0
    bpy.ops.wm.save_as_mainfile(filepath=str(destination), compress=True)
    print(f"Car-only project: {len(keep)} meshes, {len(materials)} materials, {len(bpy.data.images)} embedded images")
    print(f"Replaced missing source texture inputs: {', '.join(sorted(repaired))}")


if __name__ == "__main__":
    isolate(Path(sys.argv[sys.argv.index("--") + 1]).resolve())
