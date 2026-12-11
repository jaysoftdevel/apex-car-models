"""Fit the uploaded Prelude to its third-generation proportions and build a driving cockpit."""

from pathlib import Path
import math
import sys
import bmesh
import bpy

sys.path.insert(0,str(Path(__file__).resolve().parent))
from model_vehicle import (Trim, composite_collection, keep_objects, make_finishes,
                           map_car, place_wheel, route_faces, save_model, trim_normals)

RIDE=.512
TIRES=("Circle.004","Circle","Circle.006","Circle.001")
GROUP={
    "Plane.001":"hood_trim","Plane.002":"bumper_front","Plane.010":"bumper_rear","Plane.014":"rear_deck",
    "Plane.016":"mirror","Plane.004":"headlamp","Plane.033":"bumper_rear","Plane.034":"bumper_front",
}
MATERIAL={
    "alloys":"Wheel spokes","tyre":"Tire","body2":"Paint","chrome":"Chrome",
    "dummy":"Undertray","headlights":"Head reflector","headlights yellow":"Amber reflector",
    "red lights":"Tail lens","plastic matte":"Coated trim","windows":"Window","license plate":"license plate",
}


def source_slot(obj,m,p):
    x,y,z=p
    g=GROUP.get(obj.name,"body")
    m=MATERIAL.get(m,m)
    if obj.name=="Plane.009" and m=="Window":
        return ("windshield" if y<-.48 and abs(x)<.66 else "window_rear" if y>.94 else "side_glass",m)
    if obj.name in {"Plane.004","Plane.008","Plane.027"}:
        g="headlamp" if y<0 else "taillamp"
        if m=="lights glass":
            m="Head lens" if y<0 else "Tail glass"
        if y>0 and m=="Head reflector":
            m="Reverse lens"
    if obj.name=="Plane.016" and m=="Coated trim" and abs(x)>.87 and y>-.01:
        m="Mirror"
    return g,m


def trim(scene):
    t=Trim(composite_collection("Prelude cabin and brake hardware"))
    t.box("Cabin carpet",(0,.270,-.340),(1.528,.061,2.406),.030)
    t.box("Soft dash",(0,.816,.692),(1.508,.160,.328),.045,-.06)
    t.box("Cabin graphite",(0,.759,.523),(1.447,.122,.163),.025)
    t.box("Satin alloy",(0,.796,.430),(1.236,.008,.009),.002)
    t.box("Soft dash",(.360,.902,.520),(.343,.135,.198),.047)
    scene["relay_pivot_speedometer"]=t.dial((.425,.897,.405),.046,"speedometer",24)
    scene["relay_pivot_tachometer"]=t.dial((.301,.897,.405),.051,"tachometer",28)
    t.box("Display face",(.358,.854,.390),(.082,.009,.004),.002)
    for x in (-.609,-.079,.070,.624):
        t.vent(x,.824,.459,.109,.049)
    t.box("Cabin graphite",(0,.647,.445),(.248,.170,.073),.020)
    t.box("Display face",(0,.684,.399),(.159,.033,.016),.006)
    t.box("Gauge print",(0,.681,.390),(.110,.0065,.002),.001)
    for k in range(7):
        t.box("Satin alloy",((k-3)*.024,.641,.389),(.016,.006,.003),.001)
    for x in (-.067,0.,.067):
        t.cylinder("Coated trim",(x,.604,.394),.017,.020)
    t.box("Cabin graphite",(0,.354,-.116),(.252,.197,1.052),.044)
    t.box("Black leather",(0,.465,.118),(.108,.053,.141),.028)
    t.cylinder("Satin alloy",(0,.513,.129),.015,.096,"y")
    t.box("Black leather",(0,.578,.122),(.048,.053,.047),.021)
    t.box("Black leather",(-.067,.459,-.225),(.031,.040,.253),.013,-.13)
    for side in (-1,1):
        t.seat(side*.369,.328,-.222,.438,.542)
        t.box("Cabin graphite",(side*.720,.578,-.106),(.091,.292,1.289),.036)
        t.box("Seat cloth",(side*.672,.569,-.160),(.052,.126,.783),.022)
        t.box("Satin alloy",(side*.693,.648,.182),(.022,.025,.146),.006)
        t.box("Black leather",(side*.340,.352,-.869),(.570,.144,.529),.038)
        t.box("Seat cloth",(side*.335,.448,-.856),(.464,.077,.400),.036)
        t.box("Black leather",(side*.339,.643,-1.152),(.540,.448,.144),.040,-.165)
        t.box("Seat cloth",(side*.342,.632,-1.077),(.459,.329,.056),.033,-.165)
    t.box("Cabin carpet",(0,.842,-1.397),(1.343,.028,.381),.013)
    t.wheel(.357,.783,.229,.155)
    scene["relay_pivot_steering"]=[.357,.783,.229]
    for corner in range(4):
        side=-1. if corner%2==0 else 1.
        ax=corner//2
        radius=(.2932,.2932)[ax]
        hub=(side*(1.480 if ax==0 else 1.470)*.5,radius,1.2825 if ax==0 else -1.2825)
        x,y,z=hub
        t.cylinder_group("Brake steel",(x-side*.029,y,z),(.130 if ax==0 else .120),.016,f"wheel{corner}","x")
        t.box("Caliper",(x-side*.017,y+.042,z-.119),(.056,.097,.057),.015,group=f"brake{corner}")
    t.fuse()


def prepare(path):
    objects=[o for o in bpy.context.scene.objects if o.type=="MESH" and o.name!="Cylinder"]
    keep_objects(objects)
    make_finishes({
        "Paint":((.149,.222,.326),.246,.48),
        "Caliper":((.205,.218,.232),.43,.57),
    })
    trim_normals()
    panels=[bpy.data.objects[n] for n in ("Plane","Plane.001","Plane.002","Plane.010","Plane.011","Plane.014")]
    map_car(objects,TIRES,2.565,1.709,1.295,body_points=panels)
    for obj in objects:
        if obj.name not in TIRES:
            route_faces(obj,lambda name,p:source_slot(obj,name,p))
            if obj.name=="Cylinder.001":
                # The exterior proxy was capped across the cabin. Keep its lower shell.
                body=bmesh.new()
                body.from_mesh(obj.data)
                ceiling=[face for face in body.faces
                         if obj.data.materials[face.material_index].name=="Undertray"
                         and (obj.matrix_world @ face.calc_center_median()).z>.785]
                bmesh.ops.delete(body,geom=ceiling,context="FACES")
                body.to_mesh(obj.data)
                body.free()
            if obj.name in {"Plane","Plane.001","Plane.014","Plane.011"}:
                bpy.ops.object.select_all(action="DESELECT")
                obj.select_set(True)
                bpy.context.view_layer.objects.active=obj
                bpy.ops.object.shade_smooth_by_angle(angle=.89)
        else:
            corner=TIRES.index(obj.name)
            sign=-1. if corner%2==0 else 1.
            if obj.data.users>1:
                obj.data=obj.data.copy()
            for slot in obj.material_slots:
                slot.material=bpy.data.materials[MATERIAL.get(slot.name,slot.name)]
            place_wheel((obj,),obj,corner,(sign*(1.480 if corner<2 else 1.470)*.5,.2932,
                                            1.2825 if corner<2 else -1.2825),.2932,.195)
            obj["relay_group"]=f"wheel{corner}"
    trim(bpy.context.scene)
    save_model("Honda Prelude 2.0 Si",RIDE,path)


if __name__=="__main__":
    prepare(Path(sys.argv[sys.argv.index("--")+1]))
