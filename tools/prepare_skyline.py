"""Prepare the wide-body R34 Skyline supplied as Skyline.blend."""
from math import pi
from pathlib import Path
import sys

import bpy
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from model_vehicle import (Trim, composite_collection, keep_objects, make_finishes, map_car,
                           mesh_points, place_wheel, route_faces, save_model, trim_normals)
from prepare_rs7 import carbon_finish

RIDE = .503
AXLE = 1.3325
RADIUS = .327
WHEEL_NAMES = ("Tyre 1.001", "Tyre 1", "Tyre 2.001", "Tyre 2")
WHEEL_PARTS = ("WHEEL18", "Bolt.", "Cylinder.", "Disc plate", "body_0.", "Tyre connector.")
FINISH = {
    "sv": "Paint", "Crabon Fiber": "Carbon weave", "Nismo alloy": "Wheel spokes",
    "Tire": "Tire", "material": "Coated trim", "material01": "Satin alloy",
    "material.001": "Caliper", "Disc Spiral": "Brake steel", "Disc normal": "Brake steel",
    "Material.021": "Satin alloy", "Material.022": "Coated trim", "Material.023": "Brake steel",
    "Material.003": "Grille", "Material.005": "Chrome", "Material.006": "Brake steel",
    "Material.007": "Undertray", "Material.009": "Coated trim", "Material.010": "Coated trim",
    "Material.011": "Head reflector", "Material.012": "Chrome", "Material.013": "Coated trim",
    "Material.014": "Mirror", "Material.015": "Tail lens", "Material.025": "Satin alloy",
    "Material.027": "Coated trim", "Material.028": "Chrome", "Material.031": "Satin alloy",
    "Material.032": "Coated trim", "Front grills": "Grille", "Windshield": "Window",
    "Main head light glass": "Head lens", "Main head light glass.001": "Head reflector",
    "Material.001": "Tail lens", "Material.002": "Tail glass", "Tranparent": "Tail glass",
    "Tranparent.002": "Head reflector", "Tranparent.004": "Reverse lens",
    "Tranparent.005": "Tail lens", "Tranparent. orange": "Amber reflector",
    "SIDE INDICATORS": "Amber reflector",
}
GROUP = {
    "Front Light glass": "headlamp", "Main.001": "headlamp", "Main.002": "headlamp",
    "Rear Light  glassset": "taillamp", "Rear Light  glassset.001": "taillamp",
    "windshield": "windshield", "Rear windshield": "window_rear",
    "window front": "side_glass", "window rear": "side_glass",
    "Mirror": "mirror", "Mirror glass": "mirror", "mirror attacher": "mirror",
    "Front lip": "bumper_front", "Front  light glass": "bumper_front",
    "Rear Bumper": "bumper_rear", "Spoiler": "wing",
    "Grill_1": "bumper_front", "Grill_3": "bumper_front", "Grill_4": "bumper_front",
    "Exhaust pipe": "bumper_rear",
}


def frozen(collection):
    objects = [obj for obj in collection.objects if obj.type == "MESH" and len(obj.data.polygons)]
    matrices = {obj: obj.matrix_world.copy() for obj in objects}
    for obj in objects:
        obj.animation_data_clear()
        obj.constraints.clear()
        obj.parent = None
        obj.matrix_world = matrices[obj]
        if obj.data.users > 1:
            obj.data = obj.data.copy()
        for mod in list(obj.modifiers):
            if mod.type == "NODES" and (not mod.node_group or len(mod.node_group.nodes) <= 2):
                obj.modifiers.remove(mod)
    keep_objects(objects)
    return objects


def cabin(scene):
    t = Trim(composite_collection("Right-hand-drive cockpit"))
    x = -.354
    t.box("Cabin carpet",(0,.387,-.06),(1.44,.115,2.44),.045)
    t.box("Cabin carpet",(0,.553,-.925),(1.40,.140,.504),.039)
    t.box("Soft dash",(0,.786,.712),(1.456,.189,.378),.065, .04)
    t.box("Cabin graphite",(0,.601,.754),(1.440,.169,.193),.026)
    t.box("Soft dash",(x,.859,.565),(.387,.104,.209),.040)
    t.box("Cabin graphite",(0,.540,.032),(.224,.211,1.116),.041)
    t.box("Cabin graphite",(0,.689,.488),(.233,.261,.146),.016,-.11)
    t.box("Display face",(0,.787,.418),(.155,.077,.014),.012)
    for index in range(3):
        t.box("Gauge print",(-.049+index*.047,.782,.409),(.026,.002,.001),.0004)
        t.box("Satin alloy",(-.049+index*.047,.661,.398),(.021,.013,.008),.003)
    for side in (-1,1):
        cx=side*.363
        t.seat(cx,.459,-.259,.445,.661)
        t.box("Cabin graphite",(side*.683,.700,-.133),(.068,.410,1.469),.025)
        t.box("Black leather",(side*.645,.705,-.103),(.101,.059,.529),.015)
        t.box("Satin alloy",(side*.641,.815,.106),(.011,.026,.097),.006)
        t.vent(side*.572,.810,.549,.142,.046)
        t.vent(side*.063,.864,.538,.108,.042)
    t.box("Cabin graphite",(0,.675,.075),(.124,.035,.133),.011)
    t.cylinder("Satin alloy",(0,.706,.074),.009,.070,axis="y")
    t.box("Black leather",(0,.754,.071),(.050,.052,.054),.019)
    t.box("Gauge print",(0,.781,.070),(.018,.002,.020),.004)
    t.box("Cabin graphite",(0,.588,-.73),(.25,.213,.393),.023)
    for index in range(3):
        t.box("Satin alloy",(x-.092+index*.082,.436,.599),(.047,.088,.022),.005,-.32)
    pivot=(x,.759,.277)
    t.wheel(*pivot,.148)
    scene["relay_pivot_steering"]=pivot
    for offset, radius, label in ((-.101,.039,"speedometer"),(0,.048,"tachometer"),(.099,.032,None)):
        axis=t.dial((x+offset,.854,.453),radius,label,24 if label else 20)
        if label:
            scene["relay_pivot_"+label]=axis
    t.fuse()


def prepare(path):
    objects = frozen(bpy.data.collections["Nissan_1"])
    tires = [bpy.data.objects[name] for name in WHEEL_NAMES]
    centers = np.array([np.median(mesh_points(tire), axis=0)[:2] for tire in tires])
    wheels = [[tire] for tire in tires]
    for obj in objects:
        if obj.name.startswith(WHEEL_PARTS):
            point = np.median(mesh_points(obj), axis=0)[:2]
            nearest = int(np.argmin(np.linalg.norm(centers-point, axis=1)))
            wheels[nearest].append(obj)
    assert [len(row) for row in wheels] == [7,7,7,7], [[o.name for o in row] for row in wheels]
    map_car(objects, WHEEL_NAMES, 2.665, 1.902, 1.360, turn=pi/2,
            body_points=[bpy.data.objects["Front side kit"]])
    make_finishes({"Carbon weave": ((.13,.14,.15),.365,.29), "Paint": ((.060,.241,.598),.262,.51),
                   "Wheel spokes": ((.439,.236,.09),.344,.78),
                   "Caliper": ((.592,.052,.025),.30,.53),
                   "Gauge print": ((.65,.69,.66),.48,.02)})
    trim_normals()
    carbon_finish()
    moving = {}
    for corner, row in enumerate(wheels):
        track = 1.570 if corner<2 else 1.565
        hub = (track*(-.5 if corner%2==0 else .5), RADIUS, AXLE if corner<2 else -AXLE)
        place_wheel(row, row[0], corner, hub, RADIUS, .255)
        for obj in row:
            moving[obj] = ("brake" if obj.name.startswith(("body_0.","Tyre connector.")) else "wheel")+str(corner)
    for obj in objects:
        obj["relay_subdivision_cap"] = 2 if obj.name not in WHEEL_NAMES else 3
        obj["relay_lods"] = [.75,.285,.10] if obj in moving else [.80,.285,.075]
        label = moving.get(obj,GROUP.get(obj.name,"body"))
        def part(material, point):
            x,y,z = point
            finish = FINISH.get(material,"Coated trim")
            if obj.name=="Front side kit" and material=="sv":
                if y<-1.65 and z<.51:
                    return "bumper_front", finish
                if y>1.75 and z<.51:
                    return "bumper_rear", finish
                if y<-1.04 and z>.66 and abs(x)<.68:
                    return "hood_trim", finish
            return label,finish
        route_faces(obj,part)
        # Tag tire geometry directly so the exporter can prioritize its LODs.
        if obj in moving:
            obj["relay_group"]=label
    cabin(bpy.context.scene)
    save_model("Nissan Skyline GT-R R34", RIDE, path)


if __name__=="__main__":
    prepare(Path(sys.argv[sys.argv.index("--")+1]))
