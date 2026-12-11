"""Fit the uploaded Nissan Z33 with an editable interior and runtime part groups."""

from pathlib import Path
import math
import sys

import bpy
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parent))
from model_vehicle import (Trim, assign, composite_collection, keep_objects, make_finishes,
                           map_car, mark_smooth, place_wheel, save_model, trim_normals)

RIDE=.534
TRACK=(1.535,1.545)
RADIUS=(.32985,.33885)
WIDTH=(.225,.245)
AXLE=1.325
TIRES=("Plane.001","Plane.003","Plane.002","Plane.004")
RIMS=("Cylinder.002","Cylinder.003","Cylinder.001","Cylinder.004")

BODY = {
    "base":("Undertray","body"), "hood":("Paint","hood_trim"),
    "front bumper":("Paint","bumper_front"), "rearbumper":("Paint","bumper_rear"),
    "roof":("Paint","body"), "front fenders":("Paint","body"), "back fenders":("Paint","body"),
    "doors":("Paint","body"), "side skirts":("Paint","skirt"), "trunk":("Paint","rear_deck"),
    "mirrors":("Paint","mirror"), "exhaust":("Chrome","bumper_rear"),
    "windows":("Window","windshield"), "windows.001":("Window","rear_and_side_glass"),
    "headlights":("Head lens","headlamp"), "rear lights":("Tail lens","taillamp"),
    "rear lights.001":("Reverse lens","taillamp"),
}


def interior(scene):
    t=Trim(composite_collection("Z33 cockpit and luggage compartment"))
    t.box("Cabin carpet",(0,.239,-.171),(1.475,.083,2.369),.028)
    t.box("Cabin graphite",(0,.474,1.018),(1.39,.476,.066),.025)
    t.box("Soft dash",(0,.793,.616),(1.479,.164,.400),.064,-.09)
    t.box("Soft dash",(0,.716,.473),(1.419,.144,.171),.041)
    t.box("Cabin graphite",(0,.676,.394),(1.298,.066,.160),.023)
    t.box("Cabin graphite",(-.472,.692,.300),(.396,.137,.037),.020)
    t.box("Satin alloy",(-.47,.755,.283),(.395,.005,.005),.001)
    t.box("Soft dash",(.349,.892,.469),(.420,.162,.151),.055,-.10)
    dial_pivots={
        "tachometer":((.351,.923,.396),.068),
        "speedometer":((.451,.902,.411),.053),
    }
    for group,(pos,radius) in dial_pivots.items():
        scene[f"relay_pivot_{group}"]=t.dial(pos,radius,group)
    t.dial((.242,.902,.408),.047,None,16)
    for x in (-.148,0.,.148):
        t.dial((x,.907,.656),.046,None,16)
    for x in (-.618,.615):
        t.vent(x,.789,.452,.134,.069)
    for x in (-.075,.075):
        t.vent(x,.761,.437,.116,.052)
    t.box("Satin alloy",(0,.613,.391),(.227,.231,.044),.015,-.07)
    t.box("Display face",(0,.658,.356),(.203,.072,.020),.012)
    t.box("Gauge print",(0,.672,.342),(.121,.015,.003),.001)
    for x in (-.075,0.,.075):
        t.cylinder("Cabin graphite",(x,.550,.346),.025,.020)
        t.cylinder("Satin alloy",(x,.550,.333),.0165,.008)
    for x in np.linspace(-.073,.073,7):
        t.box("Cabin graphite",(x,.616,.343),(.013,.009,.005),.002)
    t.box("Cabin graphite",(0,.375,-.070),(.275,.283,1.159),.049,-.06)
    t.box("Satin alloy",(0,.528,.185),(.199,.040,.288),.017,-.17)
    t.box("Black leather",(0,.545,.178),(.107,.050,.137),.026,-.17)
    t.cylinder("Satin alloy",(0,.583,.174),.017,.084,"y")
    t.box("Black leather",(0,.636,.177),(.062,.069,.055),.025)
    t.box("Satin alloy",(0,.672,.177),(.035,.004,.033),.009)
    t.box("Black leather",(-.065,.532,-.174),(.040,.052,.273),.014,-.12)
    t.box("Black leather",(0,.505,-.463),(.223,.059,.300),.022)
    t.box("Cabin carpet",(0,.430,-1.051),(1.354,.065,1.193),.026)
    t.box("Soft dash",(0,.785,-.942),(1.296,.092,.183),.033)
    t.box("Satin alloy",(0,.612,-1.034),(1.278,.081,.099),.031)
    t.box("Cabin graphite",(0,.609,-1.096),(1.05,.049,.043),.015)
    for side in (-1,1):
        t.seat(side*.361,.347,-.221,.444,.552)
        t.box("Soft dash",(side*.751,.596,-.108),(.098,.271,1.266),.038)
        t.box("Black leather",(side*.704,.577,-.182),(.080,.111,.735),.019)
        t.box("Satin alloy",(side*.692,.640,.250),(.043,.024,.169),.009)
        t.box("Cabin graphite",(side*.688,.547,.103),(.047,.068,.181),.012)
        for k in range(4):
            t.box("Satin alloy",(side*.665,.592,.038+k*.027),(.015,.006,.012),.002)
        t.box("Cabin graphite",(side*.704,.827,-.120),(.043,.064,1.192),.015)
    for x,width in ((.253,.035),(.351,.046),(.425,.025)):
        t.box("Satin alloy",(x,.384,.682),(width,.095,.019),.008,-.36)
        for k in range(4):
            t.box("Display face",(x,.363+k*.015,.668-k*.005),(width*.80,.003,.003),.001,-.36)
    t.wheel(.350,.829,.236)
    scene["relay_pivot_steering"]=[.350,.829,.236]
    t.box("Cabin graphite",(0,1.151,.477),(.220,.056,.031),.017)
    t.box("Mirror",(0,1.151,.457),(.203,.046,.006),.012)
    t.fuse()


def hardware(scene):
    t=Trim(composite_collection("Brake and lighting hardware"), RIDE)
    for corner in range(4):
        front=corner<2
        side=-1. if corner%2==0 else 1.
        hub=(TRACK[not front]*side*.5,RADIUS[not front],AXLE if front else -AXLE)
        x,y,z=hub
        y-=RIDE
        disc=.162 if front else .159
        t.cylinder_group("Brake steel",(x-side*.033,y,z),disc,.022,f"wheel{corner}","x")
        t.cylinder_group("Coated trim",(x-side*.019,y,z),disc*.46,.033,f"wheel{corner}","x")
        for lug in range(5):
            angle=2.*math.pi*lug/5.
            t.cylinder_group("Chrome",(x+side*.038,y+math.sin(angle)*.046,z+math.cos(angle)*.046),
                             .010,.016,f"wheel{corner}","x")
        t.box("Caliper",(x-side*.033,y+.044,z-disc*.85),(.085,.123,.062),.025,group=f"brake{corner}")
        t.box("Satin alloy",(x+side*.009,y+.045,z-disc*.85),(.009,.058,.020),.004,group=f"brake{corner}")
    t.box("Grille",(0,.320-RIDE,1.975),(.840,.176,.052),.015,group="bumper_front")
    for strip in range(5):
        t.box("Coated trim",(0,.257-RIDE+strip*.030,2.009),(.818,.008,.013),.002,group="bumper_front")
    for side in (-1,1):
        t.box("Amber reflector",(side*.891,.56-RIDE,1.227),(.011,.026,.097),.006,group="body")
        t.box("Mirror",(side*.867,.997-RIDE,.104),(.132,.066,.009),.021,group="mirror")
        t.box("Coated trim",(side*.661,.653-RIDE,1.681),(.159,.102,.164),.032,group="headlamp")
        for slot in range(2):
            x=side*(.622+slot*.067)
            y=.645+slot*.045-RIDE
            z=1.780-slot*.106
            t.cylinder_group("Chrome",(x,y,z-.014),.049 if slot==0 else .035,.028,"headlamp")
            t.cylinder_group("Head reflector",(x,y,z+.004),.032 if slot==0 else .022,.010,"headlamp")
        t.box("Amber reflector",(side*.737,.751-RIDE,1.531),(.070,.021,.058),.007,group="headlamp")
    t.cylinder_group("Chrome",(0,.733-RIDE,1.972),.036,.010,"hood_trim","y")
    t.box("Coated trim",(0,.742-RIDE,1.972),(.053,.006,.016),.002,group="hood_trim")
    t.cylinder_group("Chrome",(0,.821-RIDE,-2.083),.031,.010,"rear_deck")
    t.box("Coated trim",(0,.821-RIDE,-2.091),(.049,.012,.007),.002,group="rear_deck")
    t.box("Coated trim",(0,.557-RIDE,-2.143),(.289,.116,.019),.009,group="bumper_rear")
    t.box("Satin alloy",(0,.557-RIDE,-2.157),(.272,.100,.007),.006,group="bumper_rear")
    t.fuse()


def prepare(path):
    scene=bpy.context.scene
    objects=[o for o in scene.objects if o.type=="MESH"]
    keep_objects(objects)
    make_finishes()
    trim_normals()
    panels=[bpy.data.objects[name] for name, (m, group) in BODY.items() if m=="Paint" and group!="mirror"]
    map_car(objects, TIRES, 2.650, 1.815, 1.318, body_points=panels)
    for name,(finish,group) in BODY.items():
        obj=assign(bpy.data.objects[name],finish,group)
        if finish in {"Paint","Window","Head lens","Tail lens","Chrome"}:
            mark_smooth(obj)
    for corner,(tire_name,rim_name) in enumerate(zip(TIRES,RIMS)):
        tire=assign(bpy.data.objects[tire_name],"Tire",f"wheel{corner}")
        rim=assign(bpy.data.objects[rim_name],"Wheel spokes",f"wheel{corner}")
        axle=corner//2
        sign=-1. if corner%2==0 else 1.
        place_wheel((tire,rim),tire,corner,(sign*TRACK[axle]*.5,RADIUS[axle], AXLE if axle==0 else -AXLE),
                    RADIUS[axle],WIDTH[axle])
        mark_smooth(tire)
        mark_smooth(rim)
    interior(scene)
    hardware(scene)
    save_model("Nissan 350Z",RIDE,path)


if __name__=="__main__":
    prepare(Path(sys.argv[sys.argv.index("--")+1]))
