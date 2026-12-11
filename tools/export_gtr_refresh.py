"""Append the authored instruments to the GT-R's calibrated three-LOD runtime asset.

Run in Blender with the prepared project. Arguments after -- are the new GLB
path and optionally the original GT-R GLB. Without the latter, rebuild its
body and wheels from the open Blender project with the original exporter.
"""
from collections import defaultdict
import json
from pathlib import Path
import struct
import sys
import tempfile

import bpy
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from export_gtr import BATCH_TRIANGLES, Glb, RIDE, body_transform, export, extract
from export_nsx import append_batch
from model_vehicle import EMISSION, FINISHES


def load_base(path):
    asset = Glb()
    with path.open("rb") as stream:
        signature, version, size = struct.unpack("<4sII", stream.read(12))
        if (signature, version, size) != (b"glTF", 2, path.stat().st_size):
            raise ValueError(f"{path} is not a valid vehicle GLB")
        length, chunk = struct.unpack("<I4s", stream.read(8))
        if chunk != b"JSON":
            raise ValueError("Missing vehicle document")
        asset.document = json.loads(stream.read(length))
        length, chunk = struct.unpack("<I4s", stream.read(8))
        if chunk != b"BIN\0" or length != size - stream.tell():
            raise ValueError("Missing vehicle geometry")
        asset.binary = bytearray(stream.read(length))
        asset.document["buffers"].clear()
    if any(node["name"].endswith(("/speedometer", "/tachometer")) for node in asset.document["nodes"]):
        raise ValueError("Use the original GT-R asset as the append source")
    return asset


def extend(base, path):
    collection = bpy.data.collections["Live GT-R instruments"]
    materials = {}
    geometry = {}
    for obj in collection.objects:
        group = obj["relay_group"]
        parts = extract(obj, 1., body_transform, lambda index: (group, obj.data.materials[index].name))
        for (_, name), segments in sorted(parts.items()):
            if name not in materials:
                color, roughness, metallic = FINISHES[name]
                pbr = {"baseColorFactor": [*color, 1], "roughnessFactor": roughness, "metallicFactor": metallic}
                materials[name] = len(base.document["materials"])
                material = {"name": name, "pbrMetallicRoughness": pbr}
                if name in EMISSION:
                    material["emissiveFactor"] = [c*EMISSION[name] for c in color]
                base.document["materials"].append(material)
            rows = np.concatenate(segments)
            scene = bpy.context.scene
            pivot = scene.get("relay_pivot_" + group)
            translation = np.array([pivot[0], pivot[1]-RIDE, pivot[2]]) if pivot is not None else None
            if translation is not None:
                rows[:, :3] -= translation
            geometry[(group, name)] = rows, None if translation is None else translation.tolist()
    for level in range(2):
        groups = defaultdict(list)
        pivots = {}
        for (group, name), (rows, pivot) in geometry.items():
            for first in range(0, len(rows), BATCH_TRIANGLES*3):
                groups[group].append(append_batch(base, rows[first:first+BATCH_TRIANGLES*3], materials[name]))
            pivots[group] = pivot
        for group, parts in groups.items():
            base.mesh(f"LOD{level}/{group}", parts, pivots[group])
    base.save(path)


if __name__ == "__main__":
    args = [Path(arg).resolve() for arg in sys.argv[sys.argv.index("--") + 1:]]
    if len(args) == 2:
        extend(load_base(args[1]), args[0])
    else:
        with tempfile.TemporaryDirectory() as folder:
            original = Path(folder) / "base.glb"
            export(original)
            extend(load_base(original), args[0])
