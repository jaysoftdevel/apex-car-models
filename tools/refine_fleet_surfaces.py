"""Bake the fleet's surface and material updates from an existing runtime GLB set.

Run with Blender 4.3 or later and its NumPy and SciPy packages.
blender -b --python-exit-code 1 --python tools/refine_fleet_surfaces.py -- BASE_ASSETS OUTPUT
"""

import argparse
from copy import deepcopy
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent))

from export_mustang import Glb
from fleet_backing import cover_geometry
from fleet_mesh import VehicleFile
from fleet_optics import DESIGNS
from fleet_surface_geometry import refine_geometry
from fleet_surface_materials import refine_materials
from fleet_surface_uv import repair_surface_uvs


def copy_vehicle(source):
    writer = Glb()
    writer.document = deepcopy(source.document)
    writer.document["buffers"] = []
    writer.binary = bytearray(source.binary)
    return writer


def texture_references(node):
    for key, value in node.items():
        if not isinstance(value, dict):
            continue
        if key.endswith("Texture") and "index" in value:
            yield value, "index"
        else:
            yield from texture_references(value)


def keep_referenced(document, key, references):
    original = [entry[field] for entry, field in references]
    active = sorted(set(original))
    indices = {index: new_index for new_index, index in enumerate(active)}
    entries = document[key]
    document[key] = [entries[index] for index in active]
    for (entry, field), index in zip(references, original):
        entry[field] = indices[index]


def compact(writer):
    """Remove replaced buffers and textures from the rigid vehicle file."""
    doc = writer.document
    primitives = [primitive for mesh in doc["meshes"] for primitive in mesh["primitives"]]
    keep_referenced(doc, "materials", [(primitive, "material") for primitive in primitives])
    keep_referenced(doc, "textures", [ref for material in doc["materials"] for ref in texture_references(material)])
    keep_referenced(doc, "images", [(texture, "source") for texture in doc["textures"]])
    accessors = [(primitive, "indices") for primitive in primitives]
    accessors.extend((primitive["attributes"], attr) for primitive in primitives for attr in primitive["attributes"])
    keep_referenced(doc, "accessors", accessors)
    views = [(entry, "bufferView") for entry in doc["accessors"] + doc["images"]]
    keep_referenced(doc, "bufferViews", views)

    data = memoryview(writer.binary)
    compacted = bytearray()
    for view in doc["bufferViews"]:
        offset = view.get("byteOffset", 0)
        compacted.extend(bytes(-len(compacted) % 4))
        view["byteOffset"] = len(compacted)
        compacted.extend(data[offset:offset + view["byteLength"]])
    writer.binary = compacted


def bake(source_path, target_path):
    source = VehicleFile(source_path)
    if source.document["asset"].get("extras", {}).get("apexSurfaceRevision") == 1:
        raise ValueError(f"{source_path} already has the refined surfaces. Use the original calibrated GLB.")
    writer = copy_vehicle(source)
    result = refine_geometry(source, writer)
    liners = cover_geometry(source, writer, source_path.stem)
    tire_uvs = refine_materials(writer, source_path.stem)
    surface_uvs = repair_surface_uvs(writer)
    writer.document["asset"].setdefault("extras", {})["apexSurfaceRevision"] = 1
    compact(writer)
    writer.save(target_path)
    print(f"{source_path.stem}: faired normals by LOD {result['faired_normals']}, "
          f"{result['close_triangles_added']} close-detail triangles, {liners} shell backing triangles, "
          f"{tire_uvs} repaired tire UV streams, {surface_uvs} remapped texture triangles, "
          f"{len(writer.document['images'])} surface textures", flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("models", nargs="*")
    args = parser.parse_args(sys.argv[sys.argv.index("--") + 1:])
    if args.input.resolve() == args.output.resolve():
        parser.error("Use a separate output directory so the calibrated sources remain available.")
    for model in args.models or DESIGNS:
        if model not in DESIGNS:
            parser.error(f"Unknown fleet model {model}")
        bake(args.input / f"{model}.glb", args.output / f"{model}.glb")
