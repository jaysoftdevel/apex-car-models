"""Rebuild the uploaded three-door hatchback's missing finishes and wheel hardware."""

from pathlib import Path
import math
import sys

import bmesh
import bpy
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parent))
from model_vehicle import (Trim, assign, composite_collection, keep_objects, make_finishes,
                           map_car, mark_smooth, place_wheel, save_model, trim_normals)
from export_gtr import source_positions

RIDE=.563
WHEELBASE=2.49
TRACK=1.418
RADIUS=.287
WIDTH=.185
TIRES=("Quad_Wheel.003","Quad_Wheel","Quad_Wheel.002","Quad_Wheel.001")
ALIAS={
    "CarColor":"Paint", "Glass":"Window", "Lampos":"Stop lens", "Chrome1":"Chrome",
    "Chrome2":"Satin alloy", "Dno_car":"Undertray", "ExterTxt":"Coated trim",
    "FM_Interior0":"Black leather", "FariFront":"Head reflector", "Kover_Black":"Cabin carpet",
    "Krisha_potolok":"Seat cloth", "MOTOR":"Coated trim", "Musicincar":"Cabin graphite",
    "Number":"Satin alloy", "OBSHIVKA_BACK":"Cabin graphite", "OBSHIVKA_Door":"Seat cloth",
    "PLASTIK":"Cabin graphite", "Plastic":"Grille", "Plastic.Black":"Coated trim",
    "RADIATOR":"Brushed fins", "Rezina":"Cabin graphite", "Rezina_Black":"Grille",
    "Ruchka_KPP":"Black leather", "SIDENYA":"Seat cloth", "TORPEDA":"Soft dash",
    "VIHLOP":"Brushed fins", "ZERKALO":"Mirror", "carburetor":"Satin alloy",
    "priborka":"Display face", "wheel2":"Brake steel", "Baraban":"Brake steel",
}
GROUPS={
    "Boot":"rear_deck", "Plane":"bumper_front", "bonnet_ok":"hood_trim",
    "bump_front_ok":"bumper_front", "bump_rear_ok":"bumper_rear",
    "salon":"cabin", "WheelRide":"steering", "fari_zad":"taillamp",
    "per_fari":"headlamp", "stekla_far":"headlamp", "windscreen_ok":"windshield",
    "StopFL":"wheel0", "StopFR":"wheel1","hub_lf.002":"brake0","hub_lf.001":"brake1",
    "podveska.002":"wheel2","podveska.001":"wheel3",
}
SPECIAL={
    "Plane":{"Chrome1":"Grille","Plastic.Black":"Grille"},
    "stekla_far":{"Glass":"Head lens","ExterTxt":"Coated trim"},
    "fari_zad":{"ExterTxt":"Tail lens"},
    "hub_lf.001":{"wheel2":"Caliper"},
    "hub_lf.002":{"wheel2":"Caliper"},
}


def refine_panels(obj):
    # Join coincident vertices along the original split shading islands.
    b=bmesh.new()
    b.from_mesh(obj.data)
    span=max(obj.matrix_world.to_scale())
    bmesh.ops.remove_doubles(b,verts=list(b.verts),dist=.00035/max(.001,span))
    for face in b.faces:
        face.smooth=True
    for edge in b.edges:
        if edge.is_manifold and all(obj.data.materials[f.material_index].name=="Paint" for f in edge.link_faces):
            edge.smooth=edge.calc_face_angle()<.89
    b.to_mesh(obj.data)
    b.free()


def rebuild_tire(obj,hub):
    b=bmesh.new()
    b.from_mesh(obj.data)
    cx,cy,cz=hub
    for face in b.faces:
        positions=[obj.matrix_world @ v.co for v in face.verts]
        radii=[math.hypot(p.z-cy,p.y+cz) for p in positions]
        if max(radii)<.201:
            face.tag=True
    bmesh.ops.delete(b,geom=[face for face in b.faces if face.tag],context="FACES")
    b.to_mesh(obj.data)
    b.free()


def ring(builder, name, hub, offset, radius1, radius2, corner):
    x,y,z=hub
    sides=72
    points=[]
    for i in range(sides):
        a=2.*math.pi*i/sides
        for radius in (radius1,radius2):
            points.append((x+offset,y+math.sin(a)*radius,z+math.cos(a)*radius))
    sign=offset>=0.
    faces=[]
    for i in range(sides):
        a=2*i
        b=2*((i+1)%sides)
        face=(a,b,b+1,a+1)
        faces.append(face if sign else face[::-1])
    mesh=bpy.data.meshes.new("Wheel lip")
    mesh.from_pydata(points,[],faces)
    obj=bpy.data.objects.new("Wheel lip",mesh)
    builder.collection.objects.link(obj)
    builder.collect(name,obj,f"wheel{corner}")


def wheels(scene):
    t=Trim(composite_collection("Multi-piece wheels and brake trim"))
    for corner,tire_name in enumerate(TIRES):
        tire=assign(bpy.data.objects[tire_name],"Tire",f"wheel{corner}")
        side=-1. if corner%2==0 else 1.
        hub=(side*TRACK*.5,RADIUS,(1. if corner<2 else -1.)*WHEELBASE*.5)
        x,y,z=hub
        place_wheel((tire,),tire,corner,hub,RADIUS,WIDTH)
        rebuild_tire(tire,hub)
        mark_smooth(tire)
        t.cylinder_group("Grille",(x+side*.012,y,z),.164,.090,f"wheel{corner}","x")
        t.cylinder_group("Wheel spokes",(x+side*.080,y,z),.100,.018,f"wheel{corner}","x")
        ring(t,"Wheel spokes",hub,side*.084,.157,.194,corner)
        ring(t,"Chrome",hub,side*.088,.188,.196,corner)
        for i in range(8):
            angle=2.*math.pi*i/8.
            dy,dz=math.sin(angle),math.cos(angle)
            # Metal ribs bridge the central hub and turned outer rim.
            name=f"wheel{corner}"
            t.cylinder_group("Satin alloy",(x+side*.091,y+dy*.121,z+dz*.121),.022,.013,name,"x")
            t.cylinder_group("Wheel spokes",(x+side*.082,y+dy*.146,z+dz*.146),.025,.018,name,"x")
        t.cylinder_group("Chrome",(x+side*.094,y,z),.045,.013,f"wheel{corner}","x")
        for i in range(4):
            angle=math.pi*(i+.25)/2.
            t.cylinder_group("Coated trim",(x+side*.100,y+math.sin(angle)*.062,z+math.cos(angle)*.062),
                             .012,.008,f"wheel{corner}","x")
        if corner>=2:
            t.box("Caliper",(x-side*.024,y+.032,z+.093),(.063,.082,.065),.012,group=f"brake{corner}")
    t.fuse()


def details(scene):
    t=Trim(composite_collection("Rebuilt lights and analogue instruments"))
    scene["relay_pivot_steering"]=[.366,.761,.336]
    scene["relay_pivot_speedometer"]=t.dial((.423,.862,.512),.047,"speedometer",24)
    scene["relay_pivot_tachometer"]=t.dial((.315,.862,.512),.047,"tachometer",24)
    for x in (-.127,0.,.127):
        t.vent(x,.735,.551,.097,.043)
    for side in (-1,1):
        for slot in range(3):
            t.box("Coated trim",(side*(.525+slot*.055),.585,1.906-slot*.007),
                  (.012,.097,.022),.005,group="headlamp")
        t.box("Amber reflector",(side*.728,.571,1.843),(.042,.077,.034),.008,group="headlamp")
        t.box("Reverse lens",(side*.510,.581,-1.877),(.089,.034,.010),.006,group="taillamp")
    t.fuse()


def prepare(path):
    objects=[o for o in bpy.context.scene.objects if o.type=="MESH" and o.name!="extra1"]
    keep_objects(objects)
    make_finishes({"Paint":((.482,.029,.066),.275,.39),"Brushed fins":((.24,.27,.31),.52,.62)})
    trim_normals()
    panels=[bpy.data.objects[name] for name in ("chassis","bump_front_ok","bump_rear_ok")]
    map_car(objects,TIRES,WHEELBASE,1.690,1.434,body_points=panels)
    for obj in objects:
        if obj.name in TIRES:
            continue
        obj["relay_group"]=GROUPS.get(obj.name,"body")
        for slot in obj.material_slots:
            original=slot.material.name if slot.material else ""
            finish=SPECIAL.get(obj.name,{}).get(original,ALIAS.get(original,"Coated trim"))
            slot.material=bpy.data.materials[finish]
        if obj.name in {"per_fari","stekla_far"}:
            mesh=obj.data
            vertices=source_positions(obj,mesh)
            mesh.materials.append(bpy.data.materials["Grille"])
            for face in mesh.polygons:
                if abs(vertices[list(face.vertices),0].mean())<.401:
                    face.material_index=len(mesh.materials)-1
        if obj.name in {"chassis","bonnet_ok","bump_front_ok","bump_rear_ok","Boot","door_lf_ok","door_rf_ok",
                        "per_fari","stekla_far","windscreen_ok","salon","WheelRide"}:
            bpy.ops.object.select_all(action="DESELECT")
            obj.select_set(True)
            bpy.context.view_layer.objects.active=obj
            bpy.ops.object.shade_smooth_by_angle(angle=.83)
            if obj.name in {"chassis","bonnet_ok","Boot","door_lf_ok","door_rf_ok"}:
                refine_panels(obj)
    wheels(bpy.context.scene)
    details(bpy.context.scene)
    save_model("Classic Hatchback",RIDE,path)


if __name__=="__main__":
    prepare(Path(sys.argv[sys.argv.index("--")+1]))
