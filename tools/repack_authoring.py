"""Resave vehicle scenes in a fresh Blender workspace.

Usage from the collector root:
    blender -b --factory-startup --python-exit-code 1 \
      --python apex-car-models/tools/repack_authoring.py -- INPUT OUTPUT
"""
from pathlib import Path
import math
import sys

import bpy
from mathutils import Quaternion, Vector


def load_clean_scene(source):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    default_scene = bpy.context.scene
    with bpy.data.libraries.load(str(source), link=False) as (available, loaded):
        loaded.scenes = available.scenes
    if len(loaded.scenes) != 1 or loaded.scenes[0] is None:
        raise ValueError(f"Expected one vehicle scene in {source}")
    scene = loaded.scenes[0]
    bpy.context.window.scene = scene
    bpy.data.scenes.remove(default_scene)
    for mesh in bpy.data.meshes:
        if mesh.validate(clean_customdata=False):
            print(f"Repaired invalid mesh data in {mesh.name}")
    return scene


def save_clean_scene(path, scene):
    bpy.context.view_layer.objects.active = None
    for obj in bpy.context.selected_objects:
        obj.select_set(False)
    # Keep studio cameras and lights available for renders while opening on the car.
    for screen in bpy.data.screens:
        for area in screen.areas:
            if area.type != 'VIEW_3D':
                continue
            space = area.spaces.active
            space.shading.type = 'SOLID'
            space.shading.color_type = 'MATERIAL'
            space.overlay.show_overlays = False
            view = space.region_3d
            view.view_perspective = 'PERSP'
            view.view_location = (0., 0., .65)
            view.view_distance = 6.7
            view.view_rotation = Quaternion(Vector((0., 0., 1.)), math.radians(-38.)) @ Quaternion(
                Vector((1., 0., 0.)), math.radians(72.))
    scene.unit_settings.system = 'METRIC'
    bpy.context.preferences.filepaths.save_version = 0
    path.parent.mkdir(parents=True, exist_ok=True)
    bpy.ops.wm.save_as_mainfile(filepath=str(path), compress=False)


if __name__ == '__main__':
    source, output = (Path(arg).resolve() for arg in sys.argv[sys.argv.index('--') + 1:])
    save_clean_scene(output, load_clean_scene(source))
