"""Rebuild the FK8 material set and driving instruments while retaining the source rig."""

from pathlib import Path
import sys
import bpy
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parent))
from model_vehicle import (Trim, composite_collection, keep_objects, make_finishes,
                           map_car, place_wheel, route_faces, save_model, trim_normals)
from prepare_rs7 import carbon_finish

RIDE=.527
TRACK=(1.600,1.593)
RADIUS=.3275
WIDTH=.245
AXLE=1.350
SUFFIX=("Ft.R","Ft.L","Bk.R","Bk.L")
FINISH={
    "FK8.Paint":"Paint","FK8.BlackMatt":"Grille","FK8.BlackGloss":"Coated trim",
    "FK8.Chrome":"Chrome","FK8.BrakeDisc":"Brake steel","FK8.Tire":"Tire","FK8.Carbon":"Carbon weave",
    "FK8.Red":"Red fabric","FK8.RedGloss":"Red trim","FK8.Interior":"Black leather",
    "FK8.Interiorlights":"Gauge print","FK8.HeadlightGlass":"Head lens","FK8.Headlight":"Head reflector",
    "FK8.HighBeam":"Head reflector","FK8.RunningLight":"Daytime ring","FK8.Taillight":"Tail lens",
    "FK8.ReverseLight":"Reverse lens","FK8.Brakelight":"Stop lens","FK8.Windshield":"Window",
    "FK8.Brown":"Brake steel","FK8.Badge":"Badge trim","FK8.Brembo":"Gauge print",
    "FK8.Gray":"Satin alloy","FK8.Engine":"Engine cast aluminum","FK8.Grille":"Grille",
    "FK8.Signal.L":"Amber reflector","FK8.Signal.R":"Amber reflector","CivicFK8_black2":"Coated trim",
}
GROUP={
    "FK8.Bumper.Bk":"bumper_rear","FK8.Bumper.Ft":"bumper_front","FK8.Hood":"hood_trim",
    "FK8.Tailgate":"rear_deck","FK8.TailgateGlass":"window_rear","FK8.Spoiler":"wing",
    "FK8.Windshield":"windshield","Fk8.Steer":"steering",
}


def chassis_slot(obj,source,position):
    name=obj.name
    x,y,z=position
    material=FINISH.get(source,"Cabin graphite")
    if name.startswith("FK8.Headlight"):
        return "headlamp",material
    if name.startswith("FK8.Taillight"):
        return "taillamp","Tail glass" if name.startswith("FK8.TaillightGlass") else material
    if name.startswith("FK8.Door."):
        if material=="Window":
            return "side_glass",material
        if abs(x)>.874 and -.20<y<.39 and z>.916:
            return "mirror","Mirror" if material=="Chrome" else material
    if name=="FK8.Tailgate" and material=="Window":
        return "window_rear",material
    if name=="Fk8.Body" and material=="Gauge print":
        return "cabin","Display face"
    if name=="FK8.Bumper.Bk" and material=="Head lens":
        material="Reverse lens" if z>.405 else "Tail glass"
    return GROUP.get(name,"body"),material


def instruments(scene, steering):
    t=Trim(composite_collection("Civic Type R live cluster"))
    scene["relay_pivot_steering"]=steering
    t.box("Display face",(.361,.922,.650),(.258,.087,.011),.008)
    t.box("Red trim",(.358,.958,.642),(.247,.004,.004),.001)
    t.box("Gauge print",(.358,.886,.644),(.211,.002,.003),.001)
    scene["relay_pivot_tachometer"]=t.dial((.429,.923,.643),.030,"tachometer",24)
    for digit in range(3):
        x=.351-digit*.027
        for segment,(dx,dy,w,h) in enumerate(((0,.012,.017,.002),(-.008,.006,.002,.010),
            (-.008,-.006,.002,.010),(0,-.012,.017,.002),(.008,-.006,.002,.010),
            (.008,.006,.002,.010),(0,0.,.017,.002))):
            group=f"speed_{digit}{segment}"
            t.box("Gauge print",(x+dx,.921+dy,.642),(w,h,.002),.0004,group=group)
            for obj in t.groups[group]:
                obj.hide_render=not (digit==2 and segment!=6)
    t.fuse()


def prepare(path):
    objects=[o for o in bpy.context.scene.objects if o.type in {"MESH","ARMATURE"} and o.name!="FK8.Needle.Tacho"]
    keep_objects(objects)
    make_finishes({
        "Paint":((.829,.817,.774),.239,.39),
        "Wheel spokes":((.058,.064,.073),.30,.72),
        "Caliper":((.61,.012,.023),.334,.42),
        "Red trim":((.52,.012,.023),.28,.34),
        "Red fabric":((.54,.014,.025),.81,.06),
        "Badge trim":((.474,.084,.093),.29,.49),
        "Carbon weave":((.063,.070,.080),.359,.435),
        "Engine cast aluminum":((.285,.30,.329),.486,.64),
    })
    trim_normals()
    carbon_finish()
    for image in bpy.data.images:
        if image.name.startswith("RS 7 carbon"):
            image.name=image.name.replace("RS 7","Civic Type R")
    for mat in ("Red fabric",):
        material=bpy.data.materials[mat]
        tree=material.node_tree
        normal=tree.nodes.new("ShaderNodeNormalMap")
        texture=tree.nodes.new("ShaderNodeTexImage")
        texture.image=bpy.data.images["Seat cloth grain"]
        normal.inputs["Strength"].default_value=.64
        tree.links.new(texture.outputs["Color"],normal.inputs["Color"])
        tree.links.new(normal.outputs["Normal"],next(n for n in tree.nodes if n.type=="BSDF_PRINCIPLED").inputs["Normal"])
    tires=["FK8.Wheel."+side for side in SUFFIX]
    panels=[bpy.data.objects[n] for n in ("Fk8.Body","FK8.Bumper.Bk","FK8.Bumper.Ft","FK8.Fender.L","FK8.Fender.R")]
    map_car(objects,tires,2.700,1.877,1.435,body_points=panels)
    for i,side in enumerate(SUFFIX):
        wheel=bpy.data.objects[tires[i]]
        brake=bpy.data.objects["FK8.WheelBrake."+side]
        place_wheel((wheel,brake),wheel,i,((-1. if i%2==0 else 1.)*TRACK[i//2]*.5,RADIUS,AXLE if i<2 else -AXLE),
                    RADIUS,WIDTH)
        wheel["relay_lods"]=[.55,.18,.064]
        route_faces(wheel,lambda name,p:(f"wheel{i}","Wheel spokes" if name=="FK8.BlackGloss" else
                                   "Red trim" if name=="FK8.Red" else FINISH[name]))
        route_faces(brake,lambda name,p:(f"brake{i}","Caliper" if name=="FK8.RedGloss" else "Gauge print"))
    for obj in objects:
        if obj.type!="MESH" or obj.name.startswith(("FK8.Wheel.","FK8.WheelBrake.")):
            continue
        route_faces(obj,lambda name,p:chassis_slot(obj,name,p))
    x,y,z=bpy.data.objects["Fk8.Steer"].matrix_world.translation
    instruments(bpy.context.scene,[float(x),float(z),float(-y)])
    save_model("Honda Civic Type R FK8",RIDE,path)


if __name__=="__main__":
    prepare(Path(sys.argv[sys.argv.index("--")+1]))
