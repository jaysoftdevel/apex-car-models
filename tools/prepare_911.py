"""Fit the uploaded 911 Carrera and separate its mirrored wheel assemblies."""

from pathlib import Path
import math
import sys
import bpy
import bmesh
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parent))
from export_gtr import source_positions
from model_vehicle import (Trim, composite_collection, keep_objects, make_finishes,
                           map_car, place_wheel, route_faces, save_model, trim_normals)

RIDE=.512
AXLE=1.175
TRACK=(1.465,1.500)
RADIUS=(.3184,.3179)
WIDTH=(.205,.255)
WHEEL_SOURCE=("Tire","Tire2","Wheels","Wheels.001","Brake","Brake disc")
FINISHES={
    "Rubber":"Coated trim","Body":"Paint","leather":"Black leather","trim":"Cabin graphite",
    "chrome":"Chrome","emii":"Head reflector","brake":"Caliper","Brake":"Brake steel",
    "Wheels":"Wheel spokes","Material":"Tire","backlight glass white":"Reverse lens",
    "backlight glass":"Tail lens","rubber":"Coated trim",
}
GROUPS={
    "BACK LIGHT":"taillamp","bACK LIGHT 2":"taillamp","Front light":"headlamp","Headlight":"headlamp",
    "H2":"headlamp","H3":"headlamp","Steer":"steering","Mirror":"mirror","Spoiler":"wing",
    "Plate front":"bumper_front","pLATE":"bumper_rear","DIFF":"bumper_front","DIFF2":"bumper_front",
    "Covers":"bumper_front","EMM":"bumper_front","Gril":"bumper_front","eXHUST":"bumper_rear","P1":"hood_trim",
}


def baked(obj):
    for modifier in obj.modifiers:
        if modifier.type=="SUBSURF":
            modifier.levels=min(2,modifier.levels)
    graph=bpy.context.evaluated_depsgraph_get()
    return bpy.data.meshes.new_from_object(obj.evaluated_get(graph),preserve_all_data_layers=True,depsgraph=graph)


def wheel_assemblies():
    collection=composite_collection("Individual wheels and brakes")
    assemblies=[{} for _ in range(4)]
    for name in WHEEL_SOURCE:
        obj=bpy.data.objects[name]
        mesh=baked(obj)
        for corner in range(4):
            front=corner<2
            if (name in {"Tire","Wheels.001"} and front) or (name in {"Tire2","Wheels"} and not front):
                continue
            half=bmesh.new()
            half.from_mesh(mesh)
            toss=[]
            for face in half.faces:
                point=obj.matrix_world @ face.calc_center_median()
                positive=point.x>.335
                if positive!=(corner%2==0) or (point.y>0.)!=front:
                    toss.append(face)
            bmesh.ops.delete(half,geom=toss,context="FACES")
            if not len(half.faces):
                half.free()
                continue
            result=bpy.data.meshes.new(f"{name} {corner+1}")
            for material in mesh.materials:
                result.materials.append(material)
            half.to_mesh(result)
            half.free()
            wheel=bpy.data.objects.new(result.name,result)
            collection.objects.link(wheel)
            wheel.matrix_world=obj.matrix_world
            assemblies[corner][name]=wheel
        bpy.data.meshes.remove(mesh)
    assert all(len(parts)==4 for parts in assemblies)
    return assemblies


def route(obj,source,position):
    name=obj.name
    x,y,z=position
    material=FINISHES.get(source.rsplit(".",1)[0],source)
    if name=="Window":
        return ("windshield" if y<-.10 and abs(x)<.63 else "window_rear" if y>.61 and abs(x)<.63 else
                "side_glass","Window")
    if name=="Headlight":
        return "headlamp","Head lens"
    if name=="H3" and material=="Chrome":
        return "headlamp","Head reflector"
    if name=="bODY":
        if y<-1.52 and z<.46:
            return ("bumper_front",material)
        if y>1.41 and z<.47:
            return ("bumper_rear",material)
        if y<-1.04 and z>.56 and abs(x)<.59:
            return ("hood_trim",material)
        if y>1.14 and z>.71 and abs(x)<.53:
            return ("rear_deck",material)
    return GROUPS.get(name,"body"),material


def gauges(scene,steer):
    t=Trim(composite_collection("Five-dial cockpit instruments"))
    pos=source_positions(steer,steer.data)
    cx,y,z=(pos.min(0)+pos.max(0))*.5
    scene["relay_pivot_steering"]=[float(cx),float(z),float(-y)]
    t.box("Soft dash",(cx,.830,.502),(.432,.129,.114),.037)
    for dx,radius,group in ((-.166,.031,None),(-.086,.041,"speedometer"),(0.,.047,"tachometer"),
                           (.085,.039,None),(.157,.031,None)):
        pivot=t.dial((cx+dx,.833,.382),radius,group,24 if group else 16)
        if group:
            scene["relay_pivot_"+group]=[float(value) for value in pivot]
    t.fuse()


def prepare(path):
    wheels=wheel_assemblies()
    chassis=[o for o in bpy.context.scene.objects if (o.type=="MESH" and len(o.data.polygons) and o.name not in WHEEL_SOURCE
             and o.name not in {part.name for row in wheels for part in row.values()}) or
             o.name=="Car 004 - Pourche 911 3d model"]
    objects=chassis+[part for row in wheels for part in row.values()]
    keep_objects(objects)
    make_finishes({"Paint":((.156,.098,.048),.275,.53),"Wheel spokes":((.53,.56,.59),.315,.73),
                   "Caliper":((.272,.214,.131),.43,.57)})
    trim_normals()
    tires=[next(part for name,part in row.items() if name.startswith("Tire")).name for row in wheels]
    map_car(objects,tires,2.350,1.770,1.305,turn=math.pi,body_points=[bpy.data.objects["bODY"]])
    for corner,row in enumerate(wheels):
        axle=corner//2
        sign=-1. if corner%2==0 else 1.
        tire=bpy.data.objects[tires[corner]]
        place_wheel(list(row.values()),tire,corner,(TRACK[axle]*sign*.5,RADIUS[axle], AXLE if axle==0 else -AXLE),
                    RADIUS[axle],WIDTH[axle])
        for name,obj in row.items():
            group=f"brake{corner}" if name=="Brake" else f"wheel{corner}"
            obj["relay_group"]=group
            obj["relay_lods"]=[.74,.26,.081]
            for slot in obj.material_slots:
                slot.material=bpy.data.materials[FINISHES[slot.name.rsplit(".",1)[0]]]
    for obj in chassis:
        if obj.type=="MESH":
            for modifier in list(obj.modifiers):
                if modifier.type=="NODES" and (not modifier.node_group or len(modifier.node_group.nodes)==0):
                    obj.modifiers.remove(modifier)
            route_faces(obj,lambda name,p:route(obj,name,p))
            if any(mod.type=="SUBSURF" for mod in obj.modifiers):
                obj["relay_subdivision_cap"]=2
                obj["relay_lods"]=[.83,.285,.075]
    gauges(bpy.context.scene,bpy.data.objects["Steer"])
    save_model("Porsche 911 Carrera",RIDE,path)


if __name__=="__main__":
    prepare(Path(sys.argv[sys.argv.index("--")+1]))
