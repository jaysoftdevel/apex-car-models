"""Isolate the supplied T-bar 300ZX and fit the 2+2 twin-turbo chassis."""
from pathlib import Path
import sys

import bmesh
import bpy

sys.path.insert(0,str(Path(__file__).resolve().parent))
from model_vehicle import (Trim, composite_collection, keep_objects, make_finishes, map_car,
                           place_wheel, route_faces, save_model, trim_normals)

RIDE=.471
TRACK=(1.495,1.535)
AXLE=(1.2895,-1.2805)
RADIUS=.3157
WIDTH=.225
WHEEL_PARTS=("tyre.001","rims","brakes","brake caliper","nuts","logo")
FINISH={
    "paintjob 4":"Paint","black glossy":"Coated trim","headlights base":"Coated trim",
    "lights chrome":"Head reflector","lights orange light":"Amber reflector",
    "exhaust":"Chrome","glass":"Window","glass smoked":"Window","red lights":"Tail lens",
    "orange lights":"Amber reflector","white leds light":"Reverse lens","Material.014":"Coated trim",
}
GROUP={
    "bumperf":"bumper_front","front panel":"bumper_front","rear bumper":"bumper_rear",
    "plate":"bumper_rear","exhaust":"bumper_rear","hood":"hood_trim","trunk":"rear_deck",
    "mirrors":"mirror","wing":"wing","sideskirts":"skirt","windshield":"windshield",
    "rear window":"window_rear","side windows":"side_glass","side windows.001":"side_glass",
    "rooftop panels":"window_roof","rear lights":"taillamp","red":"taillamp","white":"taillamp",
    "orange":"taillamp","rear light":"taillamp","front lights":"headlamp","headlight1":"headlamp",
    "headlight2":"headlamp","headlights":"headlamp","frontlights2":"headlamp",
    "frontlights3":"headlamp","frontlights3.001":"headlamp",
}


def assemblies():
    collection=composite_collection("300ZX wheel, disk and caliper geometry")
    wheels=[[] for _ in range(4)]
    for name in WHEEL_PARTS:
        source=bpy.data.objects[name]
        world=source.matrix_world.copy()
        original=source.data
        for corner in range(4):
            front=corner<2
            positive=corner%2==1
            mesh=bmesh.new()
            mesh.from_mesh(original)
            toss=[]
            for face in mesh.faces:
                x,y,z=world @ face.calc_center_median()
                in_corner=(x>0)==positive and (y<0)==front
                if not in_corner or abs(z+.678)>.455:
                    toss.append(face)
            bmesh.ops.delete(mesh,geom=toss,context="FACES")
            loose=[vertex for vertex in mesh.verts if not vertex.link_faces]
            if loose:
                bmesh.ops.delete(mesh,geom=loose,context="VERTS")
            geo=bpy.data.meshes.new(f"{name} {corner+1}")
            for slot in original.materials:
                geo.materials.append(slot)
            mesh.to_mesh(geo)
            mesh.free()
            assert len(geo.polygons)>0, name
            part=bpy.data.objects.new(geo.name,geo)
            collection.objects.link(part)
            part.matrix_world=world
            wheels[corner].append(part)
    return wheels


def cockpit(scene):
    t=Trim(composite_collection("Z32 right-hand-drive cabin"))
    t.box("Cabin carpet",(0,.337,-.006),(1.462,.114,2.45),.046)
    t.box("Cabin carpet",(0,.568,-1.157),(1.367,.102,.619),.026)
    t.box("Soft dash",(0,.725,.634),(1.462,.205,.369),.062,.065)
    t.box("Cabin graphite",(0,.537,.673),(1.426,.171,.227),.033)
    t.box("Soft dash",(0,.530,.007),(.241,.241,1.238),.051)
    t.box("Black leather",(0,.660,-.244),(.193,.052,.296),.018)
    t.box("Cabin graphite",(0,.744,.421),(.253,.284,.163),.017,-.15)
    t.box("Display face",(0,.753,.330),(.186,.052,.012),.006)
    t.box("Gauge print",(0,.758,.323),(.075,.004,.0015),.002)
    for index in range(5):
        t.box("Satin alloy",((index-2)*.034,.705,.319),(.023,.007,.011),.002)
    for side in (-1,1):
        t.seat(side*.347,.417,-.256,.407,.515)
        t.box("Cabin graphite",(side*.682,.598,-.031),(.099,.388,1.351),.028)
        t.box("Black leather",(side*.622,.627,-.041),(.118,.047,.454),.018)
        t.box("Satin alloy",(side*.62,.724,.107),(.014,.027,.092),.005)
        t.vent(side*.581,.779,.436,.148,.044)
    t.box("Seat cloth",(0,.495,-.78),(1.257,.141,.426),.056,-.05)
    t.box("Black leather",(0,.705,-1.001),(1.234,.288,.144),.040,-.26)
    t.box("Cabin graphite",(0,.633,.098),(.107,.043,.135),.011)
    t.cylinder("Satin alloy",(0,.681,.119),.010,.085,axis="y")
    t.box("Black leather",(0,.734,.118),(.053,.049,.053),.018)
    x=-.347
    t.box("Soft dash",(x,.814,.442),(.373,.104,.158),.038)
    for dx,w,title in ((-.112,.040,"speedometer"),(0,.049,"tachometer"),(.106,.034,None)):
        axis=t.dial((x+dx,.807,.365),w,title,28 if title else 18)
        if title:
            scene["relay_pivot_"+title]=axis
    for dx in (-.228,.226):
        t.box("Cabin graphite",(x+dx,.775,.378),(.087,.116,.101),.018)
        for index in range(3):
            t.box("Satin alloy",(x+dx,.738+index*.029,.321),(.031,.013,.008),.004)
    axis=(x,.710,.218)
    t.wheel(*axis,.145)
    scene["relay_pivot_steering"]=axis
    t.fuse()


def prepare(output):
    wheels=assemblies()
    originals={part for row in wheels for part in row}
    body=[o for o in bpy.context.scene.objects if o.type=="MESH" and o not in originals and
          o.name not in WHEEL_PARTS and len(o.data.polygons)]
    objects=body+list(originals)
    keep_objects(objects)
    for obj in body:
        for mod in list(obj.modifiers):
            if mod.type=="NODES" and (not mod.node_group or len(mod.node_group.nodes)<=2):
                obj.modifiers.remove(mod)
    make_finishes({"Paint":((.361,.034,.058),.258,.52),"Wheel spokes":((.497,.520,.556),.276,.85),
                   "Caliper":((.47,.039,.021),.338,.39),"Gauge print":((.625,.649,.569),.51,.03)})
    trim_normals()
    map_car(objects,[row[0].name for row in wheels],2.570,1.8,1.255,
            body_points=[bpy.data.objects["body"]])
    for corner,row in enumerate(wheels):
        axle=corner//2
        side=-.5 if corner%2==0 else .5
        place_wheel(row,row[0],corner,(TRACK[axle]*side,RADIUS,AXLE[axle]),RADIUS,WIDTH)
        finishes=("Tire","Wheel spokes","Brake steel","Caliper","Chrome","Coated trim")
        for index,(obj,finish) in enumerate(zip(row,finishes)):
            group=f"{'brake' if index==3 else 'wheel'}{corner}"
            obj["relay_group"]=group
            obj["relay_lods"]=[.15,.05,.019] if index==4 else [.81,.27,.087]
            route_faces(obj,lambda _,point:(group,finish))
    for obj in body:
        label=GROUP.get(obj.name,"body")
        def part(source,point):
            if source=="lights cover":
                return label, "Tail glass" if label=="taillamp" else "Head lens"
            return label,"Undertray" if obj.name=="base" else FINISH.get(source,"Coated trim")
        route_faces(obj,part)
        obj["relay_lods"]=[.93,.31,.11]
    cockpit(bpy.context.scene)
    save_model("Nissan 300ZX Twin Turbo",RIDE,output)


if __name__=="__main__":
    prepare(Path(sys.argv[sys.argv.index("--")+1]))
