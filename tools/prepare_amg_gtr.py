"""Fit the supplied AMG GT R model to wheel hubs, lights and live instruments."""
from pathlib import Path
import sys

import bmesh
import bpy
from mathutils import Vector
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parent))
from export_gtr import read
from model_vehicle import (Trim, assign, composite_collection, keep_objects, make_finishes, map_car,
                           place_wheel, route_faces, save_model, trim_normals)
from prepare_rs7 import carbon_finish

RIDE=.483
FRONT=1.3705
REAR=-1.2595
TRACK=(1.693,1.683)
RADIUS=(.33755,.3515)
WIDTH=(.275,.325)
TIRES=("frt","flt","brt","blt")
FINISH={
    "AMG_GT_Mango_Gr":"Paint","blackmatta":"Grille","black_m":"Coated trim","gum":"Coated trim",
    "Chrome2a":"Chrome","silver":"Satin alloy","interior_d":"Cabin graphite","Lether_2_GT":"Black leather",
    "black":"Gloss trim","carbon":"Carbon weave","Plast_Semi_Matt":"Grille",
    "Glass_Clear":"Head lens","CAR_Light":"Daytime ring","glass":"Window","windowglass":"Window",
    "clocks":"Display face","gps":"Cabin graphite","r_lights":"Tail glass","tail_lamp_bump":"Tail lens",
}


def separate_brakes(body):
    mesh=body.data
    materials=[slot.material.name if slot.material else "" for slot in body.material_slots]
    slots=read(mesh.polygons,"material_index",1,np.int32).ravel()
    matrix=np.asarray(body.matrix_world,dtype=np.float32)
    centers=read(mesh.polygons,"center",3)@matrix[:3,:3].T+matrix[:3,3]
    start=read(mesh.polygons,"loop_start",1,np.int32).ravel()
    size=read(mesh.polygons,"loop_total",1,np.int32).ravel()
    loop_vertices=read(mesh.loops,"vertex_index",1,np.int32).ravel()
    points=read(mesh.vertices,"co",3)
    uv=read(mesh.uv_layers.active.data,"uv",2) if mesh.uv_layers.active else None
    moving=composite_collection("Individual AMG brakes")
    selection=[[] for _ in range(4)]
    removed=[]
    for group,finish in (("brake_discs","Brake steel"),("amg_brakes_yell","Caliper")):
        mask=np.isin(slots,[i for i,name in enumerate(materials) if name==group])
        removed.extend(np.flatnonzero(mask))
        for corner in range(4):
            faces=np.flatnonzero(mask & ((centers[:,0]>0)==(corner%2==1)) & ((centers[:,1]<0)==(corner<2)))
            assert len(faces)>1500
            loops=np.concatenate([np.arange(start[i],start[i]+size[i]) for i in faces])
            subset, remap=np.unique(loop_vertices[loops],return_inverse=True)
            outline=np.r_[0,np.cumsum(size[faces])]
            coordinates=[remap[a:b].tolist() for a,b in zip(outline[:-1],outline[1:])]
            part_mesh=bpy.data.meshes.new(f"{finish} {corner+1}")
            part_mesh.from_pydata(points[subset].tolist(),[],coordinates)
            if uv is not None:
                layer=part_mesh.uv_layers.new()
                layer.data.foreach_set("uv",uv[loops].ravel())
            obj=bpy.data.objects.new(part_mesh.name,part_mesh)
            moving.objects.link(obj)
            obj.matrix_world=body.matrix_world
            assign(obj,finish,f"{'brake' if group=='amg_brakes_yell' else 'wheel'}{corner}")
            obj["relay_lods"]=[.75,.29,.11]
            part_mesh.polygons.foreach_set("use_smooth",np.ones(len(part_mesh.polygons),dtype=bool))
            selection[corner].append(obj)
    shell=bmesh.new()
    shell.from_mesh(mesh)
    shell.faces.ensure_lookup_table()
    bmesh.ops.delete(shell,geom=[shell.faces[int(i)] for i in removed],context="FACES")
    shell.to_mesh(mesh)
    shell.free()
    mesh.update()
    return selection


def surface(source,position):
    x,y,z=position
    material=FINISH.get(source,"Coated trim")
    if source=="Glass_Clear" or (y<-1.59 and abs(x)>.48 and z>.58 and source in {"CAR_Light","Chrome2a","silver"}):
        return "headlamp","Head reflector" if source in {"Chrome2a","silver"} else material
    if source in {"r_lights","tail_lamp_bump"}:
        return "taillamp",material
    if source=="windowglass":
        return ("windshield" if y<-.17 else "window_rear" if y>.70 else "side_glass"),material
    if abs(x)>.91 and -.24<y<.02 and z>.84:
        return "mirror","Mirror" if source=="glass" else material
    if source=="glass":
        return ("window_rear" if y>.74 and abs(x)<.62 else "side_glass"),material
    if x>.203 and x<.641 and -.148<y<.148 and .582<z<.981 and source in {"Lether_2_GT","black","Chrome2a","silver","gum"}:
        return "steering","Steering rim" if source=="Lether_2_GT" else material
    if y>1.47 and z>.959 and source in {"carbon","black_m","AMG_GT_Mango_Gr"}:
        return "wing",material
    if y<-1.63 and z<.61:
        return "bumper_front",material
    if y>1.62 and z<.55:
        return "bumper_rear",material
    if y<-1.08 and z>.712 and abs(x)<.71 and source=="AMG_GT_Mango_Gr":
        return "hood_trim",material
    if source in {"interior_d","Lether_2_GT","clocks","gps"}:
        return "cabin",material
    return "body",material


def instruments(scene,mapping):
    t=Trim(composite_collection("AMG live instrument cluster"))
    driver,y,height=mapping@Vector((.432,.029,.805))
    scene["relay_pivot_steering"]=(driver,height,-y+.0555)
    for dx,label in ((-.087,"tachometer"),(.087,"speedometer")):
        pivot=t.dial((driver+dx,.831,.175),.063,label,28)
        scene["relay_pivot_"+label]=pivot
    t.fuse()


def prepare(output):
    body=bpy.data.objects["body"]
    tires=[bpy.data.objects[name] for name in TIRES]
    make_finishes({"Paint":((.142,.356,.056),.362,.51),
                   "Wheel spokes":((.042,.047,.056),.279,.72),
                   "Caliper":((.700,.446,.042),.252,.59),
                   "AMG tire":((.033,.034,.040),.83,.01),
                   "Gloss trim":((.029,.032,.036),.245,.21),
                   "Carbon weave":((.126,.141,.155),.303,.34)})
    material=bpy.data.materials["Paint"]
    shader=next(node for node in material.node_tree.nodes if node.type=="BSDF_PRINCIPLED")
    shader.inputs["Coat Weight"].default_value=.55
    shader.inputs["Coat Roughness"].default_value=.28
    rubber=bpy.data.materials["AMG tire"]
    rubber["relay_finish"]="Tire"
    tree=rubber.node_tree
    shader=next(node for node in tree.nodes if node.type=="BSDF_PRINCIPLED")
    source=tree.nodes.new("ShaderNodeTexImage")
    source.image=bpy.data.images["tire7.jpg"]
    tree.links.new(source.outputs["Color"],shader.inputs["Base Color"])
    trim_normals()
    carbon_finish()
    brakes=separate_brakes(body)
    objects=[body,*tires,*[obj for row in brakes for obj in row]]
    keep_objects(objects)
    mapping=map_car(objects,TIRES,2.630,2.007,1.284,body_points=[body])
    for obj in objects:
        obj.location.y-=.0555
    bpy.context.view_layer.update()
    for corner,tire in enumerate(tires):
        axle=corner//2
        x=TRACK[axle]*(-.5 if corner%2==0 else .5)
        place_wheel([tire,*brakes[corner]],tire,corner,(x,RADIUS[axle],FRONT if corner<2 else REAR),
                    RADIUS[axle],WIDTH[axle])
        group=f"wheel{corner}"
        tire["relay_group"]=group
        tire["relay_lods"]=[.31,.113,.039]
        mapping_materials={"tire":"AMG tire","black_m":"Wheel spokes","Chrome2a":"Satin alloy","silver":"Coated trim"}
        route_faces(tire,lambda name,pos:(group,mapping_materials.get(name,"Coated trim")))
    body["relay_lods"]=[.54,.19,.077]
    route_faces(body,surface)
    instruments(bpy.context.scene,mapping)
    save_model("Mercedes-AMG GT R",RIDE,output)


if __name__=="__main__":
    prepare(Path(sys.argv[sys.argv.index("--")+1]))
