"""Make the linked 2020 RS 7 Sportback source local and restore its runtime finishes."""

from collections import defaultdict
from pathlib import Path
import math
import sys

import bpy
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parent))
from model_vehicle import (Trim, assign, composite_collection, keep_objects, make_finishes,
                           map_car, place_wheel, route_faces, save_model, trim_normals)
from prepare_audi import image
from prepare_supra import grained

RIDE=.581
TRACK=(1.668,1.650)
RADIUS=.36295
WIDTH=.275
AXLE=1.465
CORNERS=("FR","FL","BR","BL")
ALIASES={
    "Car_Paint_tqm":"Paint","Leather_Polyurethane_tqm":"Soft dash","Leather_Base_tqm":"Black leather",
    "Plastic_Glossy_Black_tqm":"Coated trim","Plastic_Matte_Black_tqm":"Grille",
    "Fabric_Even_tqm":"Seat cloth","Chrome_Matte_tqm":"Satin alloy",
    "Audi_Interior_tqm":"Cabin graphite","Metal_Glossy_Grey_tqm":"Satin alloy",
    "tq_Carbon_Master":"Carbon weave","Glass_Glossy_Orange-Grid_tqm":"Amber reflector",
    "Metal_Dark_tqm":"Gunmetal","Glass_Dark_Red_tqm":"Tail glass",
    "Glass_Blue_tqm":"Head lens","Color_Glossy_Red_tqm":"Tail lens",
}


def local_models():
    graph=bpy.context.evaluated_depsgraph_get()
    inputs={}
    for instance in graph.object_instances:
        if instance.is_instance and instance.object.type=="MESH" and instance.object.name.startswith("Car_Audi_RS7"):
            key=instance.object.name.split("2020_")[-1]
            inputs[key]=(instance.object.original.data,instance.matrix_world.copy())
    assert len(inputs)==10,sorted(inputs)
    collection=composite_collection("Audi RS 7 Sportback")
    objects={}
    for name,(mesh,matrix) in inputs.items():
        local=bpy.data.objects.new(name,mesh.copy())
        collection.objects.link(local)
        local.matrix_world=matrix
        objects[name]=local
    keep_objects(objects.values())
    return objects


def carbon_finish():
    coord=np.arange(432,dtype=np.float32)/432.
    u,v=np.meshgrid(coord,coord)
    crossing=(np.floor(u*12)+np.floor(v*12))%4<2
    fine=np.where(crossing,np.cos(2.*math.pi*102*u),np.cos(2.*math.pi*102*v))
    lines=.043*fine+.023*crossing
    color=image("RS 7 carbon twill",np.repeat((.148+lines)[:,:,None],3,axis=-1))
    normal=grained("RS 7 carbon twill relief",lines,.68)
    material=bpy.data.materials["Carbon weave"]
    tree=material.node_tree
    bsdf=next(node for node in tree.nodes if node.type=="BSDF_PRINCIPLED")
    tex=tree.nodes.new("ShaderNodeTexImage")
    tex.image=color
    tree.links.new(tex.outputs["Color"],bsdf.inputs["Base Color"])
    tex=tree.nodes.new("ShaderNodeTexImage")
    tex.image=normal
    bump=tree.nodes.new("ShaderNodeNormalMap")
    bump.inputs["Strength"].default_value=.49
    tree.links.new(tex.outputs["Color"],bump.inputs["Color"])
    tree.links.new(bump.outputs["Normal"],bsdf.inputs["Normal"])
    bsdf.inputs["Coat Weight"].default_value=.77
    bsdf.inputs["Coat Roughness"].default_value=.158


def body_slot(source,point):
    x,y,z=point
    mirror=abs(x)>.949 and -.81<y<-.22 and z>.94
    front_lights=y<-1.78 and .63<z<.92
    rear_lights=y>1.55 and .66<z<1.01
    if source=="Glass_Basic_tqm":
        if front_lights:
            return ("headlamp","Head lens")
        if rear_lights:
            return ("taillamp","Tail glass")
        if mirror:
            return ("mirror","Mirror")
        if y>.69 and abs(x)<.76:
            return ("window_rear","Window")
        if y<-.10 and abs(x)<.72:
            return ("windshield","Window")
        return ("side_glass","Window")
    if source=="Glass_Mirror_tqm":
        if mirror:
            return ("mirror","Mirror")
        if front_lights:
            return ("headlamp","Chrome")
        if rear_lights:
            return ("taillamp","Coated trim")
        return ("body","Chrome")
    finish=ALIASES.get(source,"Cabin graphite")
    if mirror:
        return ("mirror",finish)
    if .16<x<.58 and -.452<y<-.302 and .77<z<1.095 and source in {
        "Leather_Polyurethane_tqm","Leather_Base_tqm","Plastic_Glossy_Black_tqm","Audi_Interior_tqm",
        "Chrome_Matte_tqm","Plastic_Matte_Black_tqm","Metal_Glossy_Grey_tqm",
    }:
        return ("steering",finish)
    if front_lights and (finish=="Head lens" or abs(x)>.52 and finish in {"Coated trim","Amber reflector","Gunmetal"}):
        return ("headlamp",finish)
    if rear_lights and finish in {"Tail glass","Tail lens","Coated trim","Amber reflector"}:
        return ("taillamp",finish)
    if y<-1.82 and z<.63:
        return ("bumper_front",finish)
    if y>1.94 and z<.62:
        return ("bumper_rear",finish)
    if y<-.91 and abs(x)<.715 and z>.79 and finish=="Paint":
        return ("hood_trim",finish)
    return ("body",finish)


def lamps(source,point):
    x,y,z=point
    if y<0.:
        return ("headlamp","Daytime ring")
    if abs(x)<.10 and z>1.14:
        return ("rear_deck","Stop lens")
    return ("taillamp","Tail lens")


def digital_cluster(scene):
    t=Trim(composite_collection("RS instruments"))
    scene["relay_pivot_steering"]=[.373,.941,.394]
    t.box("Display face",(.374,.989,.604),(.307,.104,.012),.012)
    t.box("Satin alloy",(.375,.941,.596),(.290,.004,.004),.001)
    t.box("Gauge print",(.348,1.025,.596),(.078,.002,.002),.0004)
    scene["relay_pivot_tachometer"]=t.dial((.462,.993,.595),.037,"tachometer",24)
    for digit in range(3):
        x=.361-digit*.031
        w=.009
        y=.990
        for segment,(dx,dy,wid,hei) in enumerate(((0,.014,2*w,.0025),(-w,.007,.0025,.011),
            (-w,-.007,.0025,.011),(0,-.014,2*w,.0025),(w,-.007,.0025,.011),
            (w,.007,.0025,.011),(0,0.,2*w,.0025))):
            # The ones digit displays zero in the standalone file.
            group=f"speed_{digit}{segment}"
            t.box("Gauge print",(x+dx,y+dy,.594),(wid,hei,.002),.0005,group=group)
            for obj in t.groups[group]:
                obj.hide_render=not (digit==2 and segment!=6)
    t.fuse()


def prepare(path):
    objects=local_models()
    make_finishes({
        "Paint":((.061,.193,.341),.231,.54),
        "Wheel spokes":((.14,.167,.197),.29,.79),
        "Caliper":((.61,.011,.021),.32,.37),
        "Gunmetal":((.093,.110,.132),.436,.60),
        "Carbon weave":((.055,.061,.071),.36,.42),
    })
    trim_normals()
    carbon_finish()
    tires=[objects["Wheel_"+suffix+"_0"].name for suffix in CORNERS]
    map_car(list(objects.values()),tires,2.930,2.118,1.427,body_points=[objects["Body"]])
    for corner,suffix in enumerate(CORNERS):
        wheel=objects["Wheel_"+suffix+"_0"]
        brake=objects["Brake_"+suffix+"_0"]
        group=f"wheel{corner}"
        wheel["relay_group"]=group
        brake["relay_group"]=f"brake{corner}"
        wheel["relay_lods"]=[.48,.142,.050]
        brake["relay_lods"]=[.25,.093,.037]
        axle=corner//2
        sign=-1. if corner%2==0 else 1.
        place_wheel((wheel,brake),wheel,corner,(sign*TRACK[axle]*.5,RADIUS,AXLE if axle==0 else -AXLE),
                    RADIUS,WIDTH)
        for slot in wheel.material_slots:
            finish="Tire" if "Tire" in slot.name else "Wheel spokes" if "Chrome" in slot.name else "Brake steel" if "Grey" in slot.name else "Gunmetal"
            slot.material=bpy.data.materials[finish]
        for slot in brake.material_slots:
            slot.material=bpy.data.materials["Caliper"]
    route_faces(objects["Body"],body_slot)
    route_faces(objects["Lights"],lamps)
    objects["Body"]["relay_lods"]=[.64,.207,.057]
    objects["Lights"]["relay_lods"]=[.91,.54,.24]
    digital_cluster(bpy.context.scene)
    save_model("Audi RS 7 Sportback",RIDE,path)


if __name__=="__main__":
    prepare(Path(sys.argv[sys.argv.index("--")+1]))
