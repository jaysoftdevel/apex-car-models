"""Create an editable Blender scene from a revised, calibrated fleet model."""

import argparse
import json
from pathlib import Path
import sys

import bpy

sys.path.insert(0,str(Path(__file__).resolve().parent))
from fleet_sources import ASTER_GTS, FLEET_39, SOURCES


def save_authoring(source, target):
    dimensions = {item.id:item.ride for item in (*SOURCES, ASTER_GTS, *FLEET_39)}
    primary = json.loads(Path(__file__).with_name("fleet_dimensions.json").read_text())
    dimensions.update({item["slug"]:item["ride"] for item in primary if item["slug"] not in dimensions})
    ride=dimensions[source.stem]
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.import_scene.gltf(filepath=str(source.resolve()),import_pack_images=True)
    scene=bpy.context.scene
    scene.name=f"Apex Relay - {source.stem}"
    scene["model"]=source.stem
    scene["relay_ride"]=ride
    for obj in list(scene.objects):
        if obj.name.startswith("Optics/0/"):
            obj.location.z+=ride
            obj["relay_optic"]=obj.name.removeprefix("Optics/0/")
            obj.empty_display_type="ARROWS"
            obj.empty_display_size=.07
        elif obj.type=="MESH" and obj.name.startswith("LOD0/"):
            group=obj.name[5:]
            obj.location.z+=ride
            obj["relay_group"]=group
            # Direct children of the glTF scene have no local-to-parent transform.
            anchor=obj.location
            if any(abs(value)>.001 for value in (anchor.x,anchor.y,anchor.z-ride)):
                scene[f"relay_pivot_{group}"]=(anchor.x,anchor.z,-anchor.y)
            obj.name=group
        else:
            bpy.data.objects.remove(obj,do_unlink=True)
    bpy.ops.outliner.orphans_purge(do_local_ids=True,do_linked_ids=True,do_recursive=True)
    bpy.context.preferences.filepaths.save_version=0
    target.parent.mkdir(parents=True,exist_ok=True)
    bpy.ops.wm.save_as_mainfile(filepath=str(target.resolve()),compress=True)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("input",type=Path)
    p.add_argument("output",type=Path)
    args=p.parse_args(sys.argv[sys.argv.index("--")+1:])
    save_authoring(args.input,args.output)
