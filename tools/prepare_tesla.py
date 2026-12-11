"""Prepare the supplied facelift Model S body and fit the P100D cabin and hubs."""
from math import cos, pi, sin
from pathlib import Path
import sys

import bpy
import bmesh

sys.path.insert(0, str(Path(__file__).resolve().parent))
from model_vehicle import (Trim, composite_collection, keep_objects, make_finishes, map_car,
                           place_wheel, route_faces, save_model, trim_normals)

RIDE = .505
TRACK = (1.662,1.700)
STATION = (1.556,-1.404)
RADIUS = .35155
WIDTH = .245
SPLIT = ("Wheel", "Rim", "Rim Back Cover")
LIGHTS = {"Front Light","Headlight ","Headligt Glass","Led Light"}
FINISH = {
    "Car_Paint":"Paint","Logo":"Chrome","Rubber":"Coated trim","Metal":"Wheel spokes",
    "Metal 1":"Cabin graphite","Metal 2":"Head reflector","Metal 3":"Grille",
    "Material":"Tail lens","Looking Glass":"Mirror","Window":"Window",
    "Glass Shader":"Head lens","Emission":"Head reflector","Emission_1":"Daytime ring",
}


def hubs():
    collection = composite_collection("Independent Model S wheels")
    groups = [[] for _ in range(4)]
    for name in SPLIT:
        obj = bpy.data.objects[name]
        graph = bpy.context.evaluated_depsgraph_get()
        evaluated = obj.evaluated_get(graph)
        baked = bpy.data.meshes.new_from_object(evaluated, preserve_all_data_layers=True, depsgraph=graph)
        for corner in range(4):
            piece = bmesh.new()
            piece.from_mesh(baked)
            reject = []
            for face in piece.faces:
                spot = obj.matrix_world @ face.calc_center_median()
                if (spot.x>0) != (corner%2==1) or (spot.y<0) != (corner<2):
                    reject.append(face)
            bmesh.ops.delete(piece,geom=reject,context="FACES")
            loose = [vertex for vertex in piece.verts if not vertex.link_faces]
            if loose:
                bmesh.ops.delete(piece,geom=loose,context="VERTS")
            mesh = bpy.data.meshes.new(f"{name} {corner + 1}")
            for material in baked.materials:
                mesh.materials.append(material)
            piece.to_mesh(mesh)
            piece.free()
            assert len(mesh.polygons)>0, name
            part = bpy.data.objects.new(mesh.name,mesh)
            collection.objects.link(part)
            part.matrix_world = obj.matrix_world
            groups[corner].append(part)
        bpy.data.meshes.remove(baked)
    return groups


def brakes():
    t = Trim(composite_collection("Vented brakes and calipers"))
    for corner in range(4):
        axle = corner//2
        side = -1 if corner%2==0 else 1
        x = side*(TRACK[axle]*.5-.061)
        z = STATION[axle]
        radius = (.1775,.1825)[axle]
        wheel = f"wheel{corner}"
        brake = f"brake{corner}"
        t.cylinder_group("Brake steel",(x,RADIUS,z),radius,.027,wheel,"x")
        t.cylinder_group("Satin alloy",(x+side*.016,RADIUS,z),.083,.029,wheel,"x")
        for index in range(10):
            angle = 2*pi*index/10
            y = RADIUS+.122*cos(angle)
            station = z+.122*sin(angle)
            t.cylinder_group("Cabin graphite",(x+side*.014,y,station),.0022,.002,wheel,"x")
        t.box("Caliper",(x,RADIUS+.020,z-.155),(.086,.133,.057),.020,group=brake)
    t.fuse()


def center_display(t):
    t.box("Cabin graphite",(0,.833,.419),(.241,.326,.052),.021)
    t.box("Display face",(0,.833,.385),(.214,.290,.011),.010)
    t.box("Screen panel",(0,.856,.378),(.188,.219,.004),.005)
    # A quiet, legible vector layout on the vertical center panel.
    for index in range(8):
        y = .758 + .025*index
        t.box("Screen line",(-.041,y,.375),(.084,.0012,.0008),0., rotation=(index%3-1)*.08)
        t.box("Screen line",(.040,y+.004,.375),(.072,.0011,.0008),0., rotation=(index%3-1)*.14)
    for x in (-.052,-.018,.018,.052):
        t.box("Screen glyph",(x,.715,.376),(.014,.006,.002),.002)
    for y,z,a in ((.775,.373,.30),(.827,.373,1.34),(.901,.373,.56)):
        t.box("Screen route",(.008,y,z),(.071,.0022,.001),.0005, rotation=a)


def cockpit(scene):
    t = Trim(composite_collection("Model S interior and instrumentation"))
    t.box("Cabin carpet",(0,.391,-.239),(1.53,.123,2.81),.065)
    t.box("Soft dash",(0,.929,.681),(1.57,.202,.375),.078,.04)
    t.box("Interior veneer",(0,.895,.493),(1.53,.041,.058),.012)
    t.box("Cabin graphite",(0,.640,.238),(.256,.292,.744),.042)
    t.box("Black leather",(0,.752,-.156),(.228,.061,.318),.025)
    t.box("Cabin graphite",(0,.611,-1.064),(1.27,.109,.536),.046)
    t.box("Black leather",(0,.714,-1.323),(1.33,.322,.164),.045,-.19)
    t.box("Cabin carpet",(0,.630,-1.637),(1.312,.098,.366),.030)
    t.box("Cabin carpet",(0,1.353,-.043),(1.14,.033,.840),.014)
    for side in (-1,1):
        t.seat(side*.382,.465,-.325,.461,.671)
        t.box("Soft dash",(side*.742,.753,-.038),(.099,.363,1.642),.037)
        t.box("Interior veneer",(side*.693,.848,-.132),(.022,.036,.883),.007)
        t.box("Black leather",(side*.691,.714,-.191),(.124,.072,.532),.030)
        t.box("Satin alloy",(side*.668,.788,.086),(.024,.018,.086),.007)
        t.vent(side*.585,.939,.466,.187,.043)
        t.vent(side*.198,.930,.462,.099,.040)
    center_display(t)
    x = .396
    t.box("Soft dash",(x,.960,.537),(.342,.108,.156),.031)
    t.box("Display face",(x,.954,.448),(.308,.088,.023),.019)
    t.box("Screen panel",(x,.954,.434),(.283,.073,.006),.016)
    for index in range(13):
        t.box("Screen glyph",(x+.063+index*.0041,.971,.429),(.0013,.007,.002),0.)
    t.box("Screen route",(x+.093,.950,.430),(.066,.004,.002),.001)
    t.box("Screen glyph",(x+.096,.937,.430),(.056,.002,.002),.001)
    for place in range(3):
        cx = x-.042-.027*place
        y,z = .952,.428
        rows = [(0,.024,.017,.0022),(.009,.012,.0022,.018),(.009,-.012,.0022,.018),
                (0,-.024,.017,.0022),(-.009,-.012,.0022,.018),(-.009,.012,.0022,.018),(0,0,.017,.0022)]
        for segment,(dx,dy,w,h) in enumerate(rows):
            t.box("Gauge print",(cx-dx,y+dy,z),(w,h,.0012),.0003,group=f"speed_{place}{segment}")
    steering = (x,.826,.266)
    t.wheel(*steering,.147)
    scene["relay_pivot_steering"] = steering
    t.fuse()


def part(obj, material, point):
    name = obj.name
    x,y,z = point
    finish = FINISH.get(material,"Coated trim")
    if name=="Roof Top" and abs(x)<.61 and -.19<y<.96 and z>1.32:
        return "window_roof","Window"
    if name in LIGHTS:
        return "headlamp",finish
    if name=="TailLight":
        return "taillamp",finish
    if name in {"Front Bumper","Grill"}:
        return "bumper_front",finish
    if name=="Body Back" and z<.535 and y>1.69:
        return "bumper_rear",finish
    if name=="Looking Glass":
        return "mirror",finish
    if name=="Bottom":
        return "body","Undertray"
    groups = {"The Hood":"hood_trim","Trunk":"rear_deck","Front Window":"windshield",
              "Back Line":"window_rear","Side Window":"side_glass"}
    return groups.get(name,"body"),finish


def prepare(path):
    wheels = hubs()
    print("Separated wheels",flush=True)
    moving = {obj for row in wheels for obj in row}
    omit = {*SPLIT,"FE","SF","SFD"}
    body = [obj for obj in bpy.context.scene.objects
            if obj.type=="MESH" and obj not in moving and obj.name not in omit]
    objects = body+list(moving)
    keep_objects(objects)
    print("Isolated body and wheel assemblies",flush=True)
    for obj in body:
        for modifier in list(obj.modifiers):
            if modifier.type=="NODES" and (not modifier.node_group or len(modifier.node_group.nodes)<=2):
                obj.modifiers.remove(modifier)
        obj["relay_subdivision_cap"] = 2
        obj["relay_lods"] = [1.,.42,.135]
    make_finishes({"Paint":((.719,.748,.782),.229,.51),"Caliper":((.511,.020,.014),.314,.62),
                   "Wheel spokes":((.172,.185,.200),.235,.82),
                   "Black leather":((.43,.38,.32),.59,.022),"Seat cloth":((.29,.248,.204),.69,.02),
                   "Interior veneer":((.12,.079,.040),.245,.034),"Screen panel":((.021,.049,.077),.36,.04),
                   "Screen line":((.103,.164,.213),.61,.02),"Screen glyph":((.309,.441,.523),.63,.02),
                   "Screen route":((.112,.497,.761),.61,.02),"Gauge print":((.696,.791,.863),.49,.02)})
    trim_normals()
    map_car(objects, [row[0].name for row in wheels], 2.960,1.964,1.445,
            body_points=[bpy.data.objects["Doors"],bpy.data.objects["Fender"],
                         bpy.data.objects["Body Back"],bpy.data.objects["Roof Top"]])
    for obj in objects:
        obj.location.y -= .076
    bpy.context.view_layer.update()
    for corner,row in enumerate(wheels):
        axle=corner//2
        side=-.5 if corner%2==0 else .5
        place_wheel(row,row[0],corner,(TRACK[axle]*side,RADIUS,STATION[axle]),RADIUS,WIDTH)
        for obj in row:
            group=f"wheel{corner}"
            obj["relay_group"]=group
            obj["relay_lods"]=[.82,.32,.10]
            route_faces(obj,lambda name,_: (group,"Tire" if obj==row[0] else FINISH[name]))
    for obj in body:
        route_faces(obj,lambda material,point:part(obj,material,point))
    brakes()
    print("Fitted brakes",flush=True)
    cockpit(bpy.context.scene)
    save_model("Tesla Model S P100D",RIDE,path)


if __name__=="__main__":
    prepare(Path(sys.argv[sys.argv.index("--")+1]))
