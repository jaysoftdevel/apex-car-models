"""Standardize the surface maps of calibrated runtime vehicles without re-exporting mesh LODs.

blender -b --python-exit-code 1 --python tools/bake_common_finishes.py -- INPUT OUTPUT
"""
import argparse
from functools import lru_cache
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent))
from fleet_mesh import VehicleFile
from fleet_surface_materials import finish_image, repair_tire_uv, set_finish
from fleet_surface_uv import repair_surface_uvs
from refine_fleet_surfaces import compact, copy_vehicle


def bake(path, target):
    writer = copy_vehicle(VehicleFile(path))
    doc = writer.document
    doc.setdefault("images", [])
    doc.setdefault("textures", [])
    extra = doc["asset"].setdefault("extras", {})
    if extra.get("apexFinishRevision") == 2:
        raise ValueError(f"{path} already uses the calibrated finishes")

    @lru_cache(maxsize=None)
    def texture(name):
        return writer.texture(finish_image(name), "image/png", name)["index"]

    # Keep authored decals, weathering, gauges and transmission intact. Apply maps
    # only to corresponding surfaces. A separate tire material protects rubber trim.
    rubber = {}
    surfaces = set()
    for node in doc["nodes"]:
        if "mesh" not in node:
            continue
        wheel = node["name"].partition("/")[2].startswith("wheel")
        for primitive in doc["meshes"][node["mesh"]]["primitives"]:
            index = primitive["material"]
            mat = doc["materials"][index]
            name = mat["name"]
            if name == "Tire":
                if not wheel:
                    continue
                if index not in rubber:
                    from copy import deepcopy
                    rubber[index] = len(doc["materials"])
                    doc["materials"].append(deepcopy(mat))
                primitive["material"] = rubber[index]
                mat = doc["materials"][rubber[index]]
                if path.stem in ("gritline-portliner", "gritline-lorry"):
                    repair_tire_uv(writer, primitive)
            set_finish(mat, texture, wheel)
            if name in ("Textured trim", "Gritline graphite impact trim", "Weather seal"):
                mat["normalTexture"] = {"index": texture("Moulded trim grain"), "scale": .34}
            surfaces.add(name)

    if not {"Paint", "Tire"} <= surfaces:
        raise ValueError(f"{path} is missing the body or road tires")
    repaired = repair_surface_uvs(writer)
    extra["apexFinishRevision"] = 2
    compact(writer)
    writer.save(target)
    print(f"{path.stem} / {len(doc['images'])} maps / {repaired} repaired faces", flush=True)


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("source", type=Path)
    cli.add_argument("output", type=Path)
    args = cli.parse_args(sys.argv[sys.argv.index("--") + 1:])
    if args.source.resolve() == args.output.resolve():
        cli.error("Use a separate output directory")
    args.output.mkdir(exist_ok=True, parents=True)
    for path in sorted(args.source.glob("*.glb")):
        bake(path, args.output / path.name)
