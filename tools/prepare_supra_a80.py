"""Isolate the archived Supra MKIV and build its editable A80 runtime source."""
from pathlib import Path
import sys

import bpy
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parent))
from model_vehicle import (Trim, composite_collection, keep_objects, make_finishes, map_car,
                           place_wheel, route_faces, save_model, trim_normals)
from prepare_audi import image
from prepare_rs7 import carbon_finish

RIDE=.477
STATION=(1.3075,-1.2425)
TRACK=(1.520,1.525)
RADIUS=(.32165,.3179)
WIDTH=(.235,.255)
TIRES=("Front-Left-tyre.001","Front-Left-tyre","Rear-Right-tyre","Rear-Left-tyre")
AXLE_GROUPS=(("Front-Right","Front-Right-Tyre"),("Front-Left","Front-Left-Tyre"),
             ("Rear-Right","Rear-Right-tyre"),("Rear-Left","Rear-Left-Tyre"))
FINISH={
    "Car paint - Black":"Paint","Car paint - Red":"Caliper","Carbon Fiber":"Carbon weave",
    "Chrome":"Chrome","Clear-Glass":"Head lens","Clear-Glass-Taillight":"Tail glass","Dark-Gray":"Coated trim",
    "Exhaust-Carbon":"Carbon weave","Front-Bumper-Side-Marker":"Amber reflector","Headlight-glass":"Head lens",
    "Low-beam-inside":"Head reflector","Marker-Clear-Glass":"Head lens","Marker-Light":"Amber reflector",
    "Pure-White":"Satin alloy","Rotor-Gradient":"Brake steel","Rotor-No-Gradient":"Brake steel",
    "Rubber-Black":"Coated trim","Side-Marker-Orange":"Amber reflector","Side-Marker-Rear-Red":"Tail lens",
    "Taillight-Brake-1-Outside-Left":"Tail glass","Taillight-Brake-2-Left":"Tail lens",
    "Taillight-Reverse-Left.001":"Reverse lens","Taillight-Signal-left":"Amber reflector",
    "Trunk-Brake":"Tail lens","Tyre":"Supra tire","Window-Black-Frame":"Coated trim",
    "headlight-Marker-inside":"Head reflector",
}
GROUP={
    "Hood":"hood_trim","Front-Bumper":"bumper_front","Front-Marker":"bumper_front",
    "Front-Bumper-Side-Marker":"bumper_front","Intercooler":"bumper_front","Rear-Bumper":"bumper_rear",
    "Exhaust":"bumper_rear","Headlight":"headlamp","Taillight":"taillamp","Spoiler":"wing",
    "WindShield":"windshield","Side-Window":"side_glass","Side-Mirror":"mirror","Trunk":"rear_deck",
}


def bake_visible():
    visible=[]
    for obj in bpy.context.scene.objects:
        if obj.type!="MESH" or not len(obj.data.polygons):
            continue
        collections={c.name for c in obj.users_collection}
        if collections & {"Guides","Lighting"}:
            continue
        for mod in obj.modifiers:
            if mod.type=="SUBSURF":
                cap=1 if obj.name in TIRES else 2 if any(obj.name.startswith(k) for k in ("Circle","Sphere","Rim-Cap")) else 3
                mod.levels=min(cap,mod.levels)
        visible.append((obj,sorted(collections)[0]))
    bpy.context.view_layer.update()
    graph=bpy.context.evaluated_depsgraph_get()
    snapshots=[(obj.name,group,obj.matrix_world.copy(),bpy.data.meshes.new_from_object(obj.evaluated_get(graph),
                preserve_all_data_layers=True,depsgraph=graph)) for obj,group in visible]
    scene_parts={}
    collections={}
    for name,group,matrix,mesh in snapshots:
        if group not in collections:
            collections[group]=composite_collection(group.replace("-"," ")+" | A80")
        new=bpy.data.objects.new(name+" A80",mesh)
        collections[group].objects.link(new)
        new.matrix_world=matrix
        scene_parts[name]=(new,group)
    keep_objects([obj for obj,group in scene_parts.values()])
    for name,(obj,_) in scene_parts.items():
        obj.name=name
    return scene_parts


def surfaces():
    make_finishes({"Paint":((.068,.117,.174),.248,.52),
                   "Wheel spokes":((.284,.309,.339),.319,.83),
                   "Caliper":((.54,.045,.025),.315,.49),
                   "Supra tire":((.047,.049,.055),.83,.015),
                   "Carbon weave":((.123,.135,.145),.312,.32),
                   "Gauge print":((.67,.69,.59),.49,.024),
                   "Console readout":((.105,.65,.45),.41,.012)})
    trim_normals()
    carbon_finish()
    rubber=bpy.data.materials["Supra tire"]
    rubber["relay_finish"]="Tire"
    original=bpy.data.images.get("pilot_tire_sidewall_blurred.png")
    if original and original.size[0]>0:
        original.scale(4096,144)
        w,h=original.size
        pixels=np.empty(w*h*4,dtype=np.float32)
        original.pixels.foreach_get(pixels)
        mask=pixels.reshape(h,w,4)[:,:,:3]
        sidewall=image("Supra A80 tire marking",.043+.092*np.clip(mask,0,1)**1.5)
        shader=next(node for node in rubber.node_tree.nodes if node.type=="BSDF_PRINCIPLED")
        tex=rubber.node_tree.nodes.new("ShaderNodeTexImage")
        tex.image=sidewall
        rubber.node_tree.links.new(tex.outputs["Color"],shader.inputs["Base Color"])
    display=bpy.data.materials["Console readout"]
    shader=next(node for node in display.node_tree.nodes if node.type=="BSDF_PRINCIPLED")
    shader.inputs["Emission Color"].default_value=(.105,.65,.45,1.)
    shader.inputs["Emission Strength"].default_value=.41


def cockpit(scene):
    t=Trim(composite_collection("A80 cockpit"))
    t.box("Cabin carpet",(0,.380,-.097),(1.432,.110,2.405),.039)
    t.box("Soft dash",(0,.774,.619),(1.474,.197,.387),.067,-.073)
    t.box("Cabin graphite",(0,.562,.700),(1.397,.179,.241),.032)
    t.box("Soft dash",(0,.799,.686),(1.377,.036,.268),.014,.045)
    t.box("Cabin graphite",(.065,.633,.386),(.297,.335,.296),.031,-.142)
    t.box("Cabin graphite",(0,.540,-.040),(.247,.245,.922),.032)
    t.box("Black leather",(0,.668,-.239),(.206,.065,.318),.026)
    for index in range(6):
        lx=-.027+index*.032
        face=.248-.15*(.07-lx)
        t.box("Satin alloy",(lx,.680,face),(.021,.013,.008),.002)
        t.box("Console readout",(lx,.708,face+.002),(.015,.003,.0016),.0004)
    t.box("Display face",(.071,.751,.242),(.195,.039,.011),.004)
    for segment in range(6):
        t.box("Console readout",(.009+segment*.024,.751,.234),(.010,.003,.0019),0.)
    t.vent(.07,.800,.254,.198,.049)
    for side in (-1,1):
        x=side*.359
        t.seat(x,.425,-.244,.431,.570)
        t.box("Cabin graphite",(side*.674,.682,-.119),(.094,.375,1.355),.044)
        t.box("Black leather",(side*.632,.663,-.089),(.119,.064,.488),.021)
        t.box("Satin alloy",(side*.612,.756,.101),(.011,.024,.093),.004)
        t.cylinder_group("Grille",(side*.627,.530,.295),.062,.012,"cabin","x")
        t.vent(side*.564,.771,.445,.157,.041)
    t.box("Seat cloth",(0,.502,-.811),(1.246,.130,.410),.048,-.090)
    t.box("Black leather",(0,.645,-1.060),(1.266,.300,.138),.044,-.184)
    t.box("Cabin carpet",(0,.702,-1.284),(1.238,.079,.433),.029)
    t.box("Cabin graphite",(0,.645,.017),(.117,.043,.142),.014)
    t.cylinder("Satin alloy",(0,.694,.028),.008,.066,axis="y")
    t.box("Black leather",(0,.746,.031),(.048,.048,.054),.015)
    t.box("Black leather",(-.087,.677,-.122),(.037,.046,.164),.010,-.16)
    x=.362
    t.box("Soft dash",(x,.848,.471),(.372,.114,.199),.039)
    for dx,r,label in ((-.105,.039,"speedometer"),(0,.051,"tachometer"),(.106,.038,None)):
        pivot=t.dial((x+dx,.835,.363),r,label,28 if label else 20)
        if label:
            scene["relay_pivot_"+label]=pivot
    pivot=(x,.732,.206)
    t.wheel(*pivot,.146)
    scene["relay_pivot_steering"]=pivot
    for offset in (-.077,0.,.077):
        t.box("Satin alloy",(x+offset,.434,.459),(.041,.082,.013),.003,-.21)
    t.fuse()


def prepare(output):
    parts=bake_visible()
    objects=[obj for obj,group in parts.values()]
    surfaces()
    body=[parts[name][0] for name in ("Rear-end-large","Door","Front-Fender","Rear-Bumper")]
    map_car(objects,TIRES,2.550,1.810,1.275,body_points=body)
    for obj in objects:
        obj.location.y-=.0325
    bpy.context.view_layer.update()
    corner_by_group={group:corner for corner,names in enumerate(AXLE_GROUPS) for group in names}
    for corner,(first,second) in enumerate(AXLE_GROUPS):
        axle=corner//2
        side=-.5 if corner%2==0 else .5
        row=[obj for obj,group in parts.values() if group in {first,second}]
        place_wheel(row,parts[TIRES[corner]][0],corner,(TRACK[axle]*side,RADIUS[axle],STATION[axle]),RADIUS[axle],WIDTH[axle])
    for name,(obj,group) in parts.items():
        label=GROUP.get(group,"body")
        corner=corner_by_group.get(group)
        if corner is not None:
            label=f"{'brake' if 'Caliper' in name else 'wheel'}{corner}"
            obj["relay_group"]=label
            obj["relay_lods"]=[.36,.16,.058] if "rim" in name.lower() else [.67,.25,.077]
        else:
            obj["relay_lods"]=[.60,.27,.095] if group=="Intercooler" else [.92,.34,.105]
        if name=="Trunk-Glass":
            label="window_rear"
        def finish(source,_):
            material=FINISH.get(source,"Coated trim")
            if name in {"WindShield","Trunk-Glass","Side-Window-Big","Side-Window-Small"}:
                return label,"Window"
            if "rim" in name.lower():
                return label,"Wheel spokes"
            if name=="Reverse":
                return "taillamp","Reverse lens"
            if name=="Plane.014":
                return "mirror","Mirror"
            return label,material
        route_faces(obj,finish)
    cockpit(bpy.context.scene)
    save_model("Toyota Supra MKIV Twin Turbo",RIDE,output)


if __name__=="__main__":
    prepare(Path(sys.argv[sys.argv.index("--")+1]))
