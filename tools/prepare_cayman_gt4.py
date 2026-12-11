"""Restore the archived 718 Cayman GT4 and prepare its in-game assembly."""
from math import pi
from pathlib import Path
import sys

import bpy
from mathutils import Vector
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parent))
from model_vehicle import (Trim, composite_collection, keep_objects, make_finishes, map_car,
                           mesh_points, place_wheel, route_faces, save_model)
from prepare_audi import image
from prepare_rs7 import carbon_finish

RIDE=.489
TRACK=(1.538,1.534)
AXLE=(1.254,-1.230)
RADIUS=(.33975,.3425)
WIDTH=(.245,.295)
TIRES=("wheel.Ft.L.003","wheel.Ft.L.002","wheel.Ft.L.004","wheel.Ft.L.001")
FINISH={
    "Body_color":"Paint","glass":"Window","headlight_steel":"Brushed steel",
    "wipers_mateblack":"Coated trim","headlight_black":"Cabin graphite","mirrors":"Mirror",
    "taillights":"Tail lens","blinkers":"Daytime ring","leather":"GT4 leather",
    "carbon_fiber":"Carbon weave","plate":"GT4 plate","caliper":"Caliper",
    "chrome":"Chrome","GT4SEATBADGE":"Satin alloy","screen":"Display face",
}


def packed(path,data=False,side=0):
    source=bpy.data.images.load(str(path),check_existing=True)
    if data:
        source.colorspace_settings.name="Non-Color"
    if side and max(source.size)>side:
        width,height=source.size
        source.scale(round(width*side/max(width,height)),round(height*side/max(width,height)))
        width,height=source.size
        pixels=np.empty(width*height*4,dtype=np.float32)
        source.pixels.foreach_get(pixels)
        return image(path.stem+" GT4",pixels.reshape(height,width,4)[:,:,:3],data=data)
    return source


def texture(name,asset,normal=0.):
    material=bpy.data.materials[name]
    tree=material.node_tree
    shader=next(node for node in tree.nodes if node.type=="BSDF_PRINCIPLED")
    tex=tree.nodes.new("ShaderNodeTexImage")
    tex.image=asset
    if normal:
        relief=tree.nodes.new("ShaderNodeNormalMap")
        relief.inputs["Strength"].default_value=normal
        tree.links.new(tex.outputs["Color"],relief.inputs["Color"])
        tree.links.new(relief.outputs["Normal"],shader.inputs["Normal"])
    else:
        tree.links.new(tex.outputs["Color"],shader.inputs["Base Color"])


def surfaces(source):
    make_finishes({"Paint":((.805,.510,.020),.244,.49),"Wheel spokes":((.21,.235,.263),.278,.77),
                   "Caliper":((.567,.035,.020),.316,.48),"GT4 leather":((.039,.039,.041),.62,.02),
                   "GT4 tire":((.031,.033,.037),.81,.02),"GT4 plate":((.66,.68,.71),.40,.10),
                   "Brushed steel":((.46,.48,.52),.29,.82),"Carbon weave":((.10,.12,.15),.328,.28)})
    bpy.data.materials["GT4 tire"]["relay_finish"]="Tire"
    carbon_finish()
    texture("Carbon weave",packed(source/"fibre carbo/carbon_fiber_vtwill_weave_normal.png",True,1250),.46)
    texture("GT4 leather",packed(source/"leatherporsche/brown_leather_nor_gl_2k.exr",True,1152),.49)
    texture("GT4 plate",packed(source/"German_license_plate.svg.png"))
    image_data=packed(source/"Tire/sidewall.png",True,1300)
    w,h=image_data.size
    p=np.empty(w*h*4,dtype=np.float32)
    image_data.pixels.foreach_get(p)
    mask=p.reshape(h,w,4)[:,:,0]
    gray=.033+.061*np.clip(mask,0.,1.)**3
    texture("GT4 tire",image("GT4 sidewall markings",np.repeat(gray[:,:,None],3,axis=2)))
    rotor=packed(source/"Tire/brake_di.png",True,1050)
    w,h=rotor.size
    data=np.empty(w*h*4,dtype=np.float32)
    rotor.pixels.foreach_get(data)
    color=.18+.39*np.clip(data.reshape(h,w,4)[:,:,:3],0.,1.)
    texture("Brake steel",image("GT4 brake machining",color))


def chassis_lods(name):
    if name=="Studio_Car252":
        return [.26,.126,.044]
    if name.startswith("Studio_Car236") or name=="Studio_Car274":
        return [.43,.194,.058]
    if name=="Studio_Car11":
        return [.57,.28,.11]
    return [.86,.31,.083]


def trim_group(obj, source, point):
    x,y,z=point
    number=obj.name.removeprefix("Studio_Car")
    label="body"
    material=FINISH.get(source,"Coated trim")
    if number.startswith("236") or number=="274":
        # The source wheel rim, spokes and hub are modeled together in the interior mesh.
        if number=="236" and .157<x<.515 and -.296<y<-.169 and .56<z<.89:
            return "steering","Steering rim"
        return "cabin",material
    if number=="66":
        label="side_glass" if abs(x)>.62 else "windshield" if y<-.30 else "window_rear"
        return label,"Window"
    if number=="276":
        return "taillamp","Tail lens"
    if number=="198":
        return "mirror","Mirror"
    if number in {"187.001","187.002","11","148","73"}:
        return "headlamp",{"glass":"Head lens","headlight_steel":"Head reflector"}.get(source,material)
    if number=="277":
        if y>1.26 and z>1.02:
            return "wing",material
        if y<-1.64 and z<.53:
            return "bumper_front",material
        if y>1.65 and z<.58:
            return "bumper_rear",material
        if y<-.94 and z>.71 and abs(x)<.63:
            return "hood_trim",material
    if number in {"187","252"} and y>1.62:
        return "bumper_rear",material
    return label,material


def instruments(scene, mapping):
    t=Trim(composite_collection("Live 718 instrument needles"))
    driver,y,height=mapping@Vector((-.2505,.087,.646))
    scene["relay_pivot_steering"]=(driver,height,-y)
    for dx,r,label in ((-.091,.037,"speedometer"),(0,.052,"tachometer"),(.103,.037,None)):
        pivot=t.dial((driver+dx,.801,.390),r,label,28 if label else 20)
        if label:
            scene["relay_pivot_"+label]=pivot
    t.fuse()


def prepare(output):
    source=Path(bpy.data.filepath).parent/"Texture"
    objects=[o for o in bpy.context.scene.objects
             if o.type=="MESH" and o.name.startswith(("Studio_Car","wheel."))]
    tires=[bpy.data.objects[name] for name in TIRES]
    centers=np.array([(mesh_points(t).min(0)+mesh_points(t).max(0))*.5 for t in tires])
    wheels=[[tire] for tire in tires]
    for obj in bpy.data.collections["Base_07"].objects:
        points=mesh_points(obj)
        if np.ptp(points[:,0])>.5:
            continue
        center=(points.min(0)+points.max(0))*.5
        nearest=np.argmin(np.linalg.norm(centers-center,axis=1))
        wheels[nearest].append(obj)
    keep_objects(objects)
    surfaces(source)
    mapping=map_car(objects,TIRES,2.484,1.801,1.269,turn=pi,body_points=[bpy.data.objects["Studio_Car277"]])
    moving={}
    for corner,row in enumerate(wheels):
        axle=corner//2
        side=-.5 if corner%2==0 else .5
        place_wheel(row,row[0],corner,(TRACK[axle]*side,RADIUS[axle],AXLE[axle]),RADIUS[axle],WIDTH[axle])
        for obj in row:
            moving[obj]=corner
    for obj in objects:
        if obj.data.users>1:
            obj.data=obj.data.copy()
        if obj in moving:
            label=f"wheel{moving[obj]}"
            material=obj.data.materials[0].name if len(obj.data.materials) and obj.data.materials[0] else ""
            if obj in tires:
                finish="GT4 tire"
            elif material=="caliper":
                label=f"brake{moving[obj]}"
                finish="Caliper"
            elif material=="BRAKE Disk":
                finish="Brake steel"
            else:
                finish="Wheel spokes" if material=="headlight_steel" else "Coated trim"
            obj["relay_group"]=label
            obj["relay_lods"]=[.89,.31,.11]
            route_faces(obj,lambda m,p:(label,finish))
        else:
            obj["relay_lods"]=chassis_lods(obj.name)
            route_faces(obj,lambda m,p:trim_group(obj,m,p))
    instruments(bpy.context.scene,mapping)
    save_model("Porsche 718 Cayman GT4",RIDE,output)


if __name__=="__main__":
    prepare(Path(sys.argv[sys.argv.index("--")+1]))
