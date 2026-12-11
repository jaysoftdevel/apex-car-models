"""Bake the revised fleet from the calibrated 0.0.6 vehicle assets.

Run with Blender 4.3 or later and its NumPy and SciPy packages.
blender -b --python tools/rework_calibrated_fleet.py -- BASE_ASSETS OUTPUT
"""
import argparse
from pathlib import Path
import sys

sys.path.insert(0,str(Path(__file__).resolve().parent))
from fleet_mesh import EXTERIOR, VehicleFile, cleaned_parts, near_wheel_sweeps, save_parts, stitch, wheel_rig
from fleet_optics import DESIGNS, add_optics, material_set
from fleet_lods import trim_distant_detail


def bake(source_path, target):
    model=source_path.stem
    source=VehicleFile(source_path)
    glb=source.writer()
    mats=material_set(glb)
    paint=next(i for i,mat in enumerate(source.materials) if mat["name"]=="Paint")
    for level in range(3):
        parts=list(cleaned_parts(source,level,mats["surround"],paint))
        shell=[part for part in parts if part.group in EXTERIOR or part.group.startswith(("headlamp_","taillamp_"))]
        near_wheel_sweeps(shell,wheel_rig(parts,source.materials),glb.document["materials"])
        stitch(shell,glb.document["materials"],level)
        anchors=add_optics(parts,model,mats,level)
        trim_distant_detail(parts,glb.document["materials"],model,level)
        for name,mount in sorted(anchors.items()):
            glb.document["scenes"][0]["nodes"].append(len(glb.document["nodes"]))
            glb.document["nodes"].append({"name":f"Optics/{level}/{name}",**mount})
        count=save_parts(glb,level,parts)
        print(f"{model} LOD{level}: {count:,} triangles",flush=True)
    glb.save(target)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("input",type=Path)
    p.add_argument("output",type=Path)
    p.add_argument("models",nargs="*",choices=tuple(DESIGNS))
    opts=p.parse_args(sys.argv[sys.argv.index("--")+1:])
    if opts.input.resolve()==opts.output.resolve():
        p.error("Use a separate output directory so the calibrated sources remain available.")
    for name in opts.models or DESIGNS:
        bake(opts.input/f"{name}.glb",opts.output/f"{name}.glb")
