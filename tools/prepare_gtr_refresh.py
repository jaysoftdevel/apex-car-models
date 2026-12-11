"""Fit live instrumentation to the supplied rigged GT-R NISMO Blender project."""
from math import pi
from pathlib import Path
import sys

import bpy
from mathutils import Matrix

sys.path.insert(0, str(Path(__file__).resolve().parent))
from export_gtr import FRONT, RAW_Y, REAR, RIDE, X_ORIGIN, X_SCALE, Z_FLOOR, Z_SCALE
from model_vehicle import FINISHES, Trim, save_model
from prepare_audi import principled

INSTRUMENT_FINISHES = ("Cabin graphite", "Satin alloy", "Display face", "Gauge print", "Gauge needle")


def prepare(path):
    for name in INSTRUMENT_FINISHES:
        color, roughness, metallic = FINISHES[name]
        shader = principled(bpy.data.materials.new(name), color, roughness, metallic)
        if name in {"Gauge print", "Gauge needle"}:
            shader.inputs["Emission Color"].default_value = (*color, 1)
            shader.inputs["Emission Strength"].default_value = .7
    collection = bpy.data.collections.new("Live GT-R instruments")
    scene = bpy.context.scene
    scene.collection.children.link(collection)
    trim = Trim(collection)
    depth_scale = (RAW_Y[2] - RAW_Y[1]) / (REAR - FRONT)
    trim.to_blender = Matrix(((1/X_SCALE, 0, 0, X_ORIGIN),
                              (0, 0, depth_scale, RAW_Y[1] - FRONT*depth_scale),
                              (0, 1/Z_SCALE, 0, Z_FLOOR), (0, 0, 0, 1)))
    for offset, radius, label in ((-.111, .049, "speedometer"), (0., .057, "tachometer"), (.111, .049, None)):
        pivot = trim.dial((.322 + offset, 1.032, .753), radius, label)
        if label:
            scene["relay_pivot_" + label] = pivot
    trim.box("Cabin graphite", (.322, 1.032, .780), (.346, .143, .043), .023)
    for x in (.189, .218, .403, .432):
        trim.box("Gauge print", (x, .997, .736), (.008, .0014, .0018), rotation=pi/2)
    trim.fuse()
    # Keep the new cluster attached to the original body when posing the rig.
    for obj in collection.objects:
        obj.parent = bpy.data.objects["Body"]
        obj.matrix_parent_inverse = obj.parent.matrix_world.inverted()
    save_model("Nissan GT-R NISMO", RIDE, path)


if __name__ == "__main__":
    prepare(Path(sys.argv[sys.argv.index("--") + 1]))
