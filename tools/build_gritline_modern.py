"""Refit a Gritline family Blender project and bake a corresponding runtime GLB.

Open the previous editable project with Blender, then run this script with the
body style, destination .blend and destination .glb after --.
"""

from argparse import ArgumentParser
from pathlib import Path
import sys

import bpy
from mathutils import Vector

sys.path.insert(0,str(Path(__file__).resolve().parent))
import build_gritline_modern_cabin as cabin
import build_gritline_modern_detail as detail
import build_gritline_modern_front as front
import build_gritline_modern_tail as tail
from export_vehicle import export


def refit(scene,api,style):
    detail.shape_canopy(scene,style)
    detail.finish_wheels(scene,api,style)
    front.apply(scene,api,style)
    cabin.apply(scene,api,style)
    tail.apply(scene,api,style)
    scene['model_revision']='0.0.43'


def restore_paint_atlas():
    paint=bpy.data.materials['Paint']
    nodes=paint.node_tree.nodes
    links=paint.node_tree.links
    base=nodes.get('Principled BSDF').inputs['Base Color']
    if base.is_linked:
        source=base.links[0].from_node
        if source.type=='MIX_RGB' and source.blend_type=='MULTIPLY' and source.inputs[1].is_linked:
            links.new(source.inputs[1].links[0].from_socket,base)


def update_view(scene,existing,style):
    for obj in set(scene.objects)-existing:
        if obj.type!='MESH':
            continue
        group=obj.get('relay_group','')
        if group.startswith(('headlamp','taillamp','signal')):
            name='Exterior lamps'
        elif group.startswith(('wheel','brake')):
            name='Wheels and brakes'
        elif group.startswith(('cabin','steering','speedometer','tachometer')):
            name='Interior'
        else:
            name='Bodywork and chassis'
        collection=bpy.data.collections.get(name)
        if collection and obj.name not in collection.objects:
            collection.objects.link(obj)
            for previous in list(obj.users_collection):
                if previous!=collection:
                    previous.objects.unlink(obj)
    # Keep authored mount points from obscuring the body in the initial view.
    for screen in bpy.data.screens:
        for area in screen.areas:
            if area.type=='VIEW_3D':
                area.spaces.active.overlay.show_relationship_lines=False
                area.spaces.active.overlay.show_extras=False
    if scene.camera:
        camera=scene.camera
        camera.location=(-5.38,-7.70,2.88 if style!='Van' else 3.13)
        center=Vector((0.,.04,.67 if style!='Van' else .79))
        camera.rotation_euler=(center-camera.location).to_track_quat('-Z','Y').to_euler()
        camera.data.lens=57


def main():
    import build_gritline as api

    parser=ArgumentParser(description=__doc__)
    parser.add_argument('style',choices=front.FRONTS)
    parser.add_argument('blend',type=Path)
    parser.add_argument('glb',type=Path)
    args=parser.parse_args(sys.argv[sys.argv.index('--')+1:])
    scene=bpy.context.scene
    existing=set(scene.objects)
    refit(scene,api,args.style)
    update_view(scene,existing,args.style)
    bpy.context.view_layer.update()
    bpy.ops.wm.save_as_mainfile(filepath=str(args.blend.resolve()),compress=True)
    restore_paint_atlas()
    privacy=bpy.data.materials.get('Wagon rear privacy glazing')
    if privacy:
        privacy['relay_finish']='Window'
    scene['relay_traffic_export']=args.style!='Hatchback'
    export(args.glb.resolve())


if __name__=='__main__':
    main()
