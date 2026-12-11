"""Fit the joined Corolla sedan mesh without discarding the authored surface detail."""

from pathlib import Path
import math
import sys
import bpy
import numpy as np
from mathutils import Matrix

sys.path.insert(0,str(Path(__file__).resolve().parent))
from export_gtr import read, source_positions
from model_vehicle import (Trim, composite_collection, keep_objects, make_finishes,
                           route_faces, save_model, trim_normals, wheel_pivot)

RIDE=.549
AXLE=1.30
RADIUS=.306
WIDTH=.195
TRACK=(1.480,1.460)
FINISH={
    "black_m":"Coated trim","chrome":"Chrome","plate":"Plate enamel","black":"Undertray","gum":"Grille",
    "body":"Paint","d_glass":"Window","glass":"Head lens","r_glass":"Tail glass",
    "chrome_bump":"Chrome","lamp_glass_bump":"Reverse lens","orange":"Amber reflector","door":"Cabin graphite",
    "stwheel":"Black leather","dash":"Soft dash","silver":"Wheel spokes",
}


def classify(obj):
    mesh=obj.data
    names=[slot.material.name for slot in obj.material_slots]
    source=read(mesh.polygons,"material_index",1,np.int32).ravel()
    verts=source_positions(obj,mesh)
    loopverts=read(mesh.loops,"vertex_index",1,np.int32).ravel()
    loopcount=read(mesh.polygons,"loop_total",1,np.int32).ravel()
    scene=bpy.context.scene
    mats=np.array(names,dtype=object)[source]
    centers=read(mesh.polygons,"center",3)
    matrix=np.asarray(obj.matrix_world)
    centers=centers@matrix[:3,:3].T+matrix[:3,3]
    x,y,z=centers.T
    original_x,original_y,original_z=verts.T
    for i in range(4):
        sign=-1. if i%2==0 else 1.
        ax=i//2
        station=-AXLE if ax==0 else AXLE
        part=(x*sign>.56)&(abs(y-station)<.38)&(z<.66)&np.isin(mats,["gum","silver"])
        ids=np.unique(loopverts[np.repeat(part,loopcount)])
        using=ids[(original_z[ids]<.68) & (abs(original_y[ids]-station)<.37)]
        contact=using[(original_x[using]*sign>.60)&
                      (np.hypot(original_y[using]-station,original_z[using]-.323)>.29)]
        points=verts[contact]
        lo,hi=points.min(0),points.max(0)
        source_hub=(lo+hi)*.5
        target=np.array((TRACK[ax]*sign*.5,station,RADIUS))
        scale=np.array((WIDTH/(hi[0]-lo[0]),2.*RADIUS/(hi[1]-lo[1]),2.*RADIUS/(hi[2]-lo[2])))
        verts[using]=target+(verts[using]-source_hub)*scale
        wheel_pivot(scene,i,(target[0],RADIUS,-station))
    local=(verts-matrix[:3,3])@np.linalg.inv(matrix[:3,:3]).T
    mesh.vertices.foreach_set("co",np.float32(local).ravel())
    mesh.update()


def slot(source,point):
    x,y,z=point
    front=y<-1.48
    rear=y>1.56
    if source in {"gum","silver"} and abs(x)>.54 and z<.64:
        axle=0 if y<0 else 1
        radius=math.hypot(abs(y)-AXLE,z-RADIUS)
        if abs(abs(y)-AXLE)<.370 and radius<.359:
            corner=2*axle+(x>=0.)
            if source=="gum" and radius<.238:
                return f"brake{corner}","Caliper"
            finish="Tire" if source=="gum" else "Wheel spokes"
            return f"wheel{corner}",finish
    finish=FINISH[source]
    if abs(x)>.768 and -.92<y<-.45 and z>.94:
        return "mirror","Mirror" if source in {"glass","chrome"} else finish
    if source in {"d_glass","glass"} and z>1.025 and -1.34<y<1.78:
        return ("windshield" if y<-.48 and abs(x)<.66 else "window_rear" if y>.99 else "side_glass","Window")
    if source=="glass" and rear:
        return "taillamp","Tail glass"
    if source=="r_glass" or (source=="orange" and rear):
        return "taillamp","Tail lens" if source=="r_glass" else finish
    if source=="lamp_glass_bump":
        return "taillamp","Reverse lens"
    if source=="stwheel":
        return "steering",finish
    if front and source in {"glass","chrome","black_m","orange","chrome_bump"} and .62<z<.91:
        return "headlamp",finish
    if y<-1.49 and z<.62:
        return "bumper_front",finish
    if y>1.62 and z<.63:
        return "bumper_rear",finish
    if y<-1.10 and z>.78 and abs(x)<.73 and finish=="Paint":
        return "hood_trim",finish
    if y>1.67 and z>.81 and abs(x)<.60 and finish=="Paint":
        return "rear_deck",finish
    return "body",finish


def cockpit(scene):
    t=Trim(composite_collection("Corolla seats, switches and instruments"))
    scene["relay_pivot_steering"]=[.382,.921,.394]
    t.box("Cabin carpet",(0,.249,-.450),(1.428,.108,2.447),.038)
    t.box("Soft dash",(.383,1.012,.548),(.314,.125,.116),.040)
    scene["relay_pivot_speedometer"]=t.dial((.419,1.010,.476),.050,"speedometer",24)
    scene["relay_pivot_tachometer"]=t.dial((.331,1.003,.476),.039,"tachometer",24)
    t.box("Cabin graphite",(0,.423,-.033),(.277,.209,1.064),.041)
    t.box("Soft dash",(0,.678,.550),(.226,.288,.128),.022)
    t.box("Display face",(0,.719,.478),(.185,.050,.020),.007)
    t.box("Gauge print",(0,.728,.465),(.140,.011,.002),.001)
    for x in (-.075,.0,.075):
        t.vent(x,.838,.498,.071,.036)
        t.cylinder("Satin alloy",(x,.639,.462),.018,.011)
    t.box("Black leather",(0,.541,.208),(.068,.086,.061),.025)
    for side in (-1,1):
        t.seat(side*.353,.357,-.236,.426,.574)
        t.box("Cabin graphite",(side*.721,.61,-.098),(.083,.290,1.290),.029)
        t.box("Seat cloth",(side*.673,.59,-.121),(.068,.121,.828),.020)
        t.box("Satin alloy",(side*.654,.649,.223),(.018,.021,.131),.006)
    t.box("Seat cloth",(0,.346,-.942),(1.302,.171,.623),.046)
    t.box("Black leather",(0,.658,-1.232),(1.298,.564,.153),.047,-.154)
    for x in (-.402,.402):
        t.box("Seat cloth",(x,.946,-1.280),(.208,.172,.095),.027,-.13)
    for sign in (-1,1):
        for projector in range(2):
            t.cylinder_group("Head reflector",(sign*(.616+projector*.068),.704,1.945-projector*.063),.032,.011,"headlamp")
    t.fuse()


def prepare(path):
    obj=bpy.data.objects["Toyota Corolla"]
    keep_objects([obj])
    make_finishes({
        "Paint":((.338,.386,.421),.226,.62),
        "Caliper":((.21,.23,.26),.37,.51),
        "Plate enamel":((.58,.61,.62),.56,.04),
    })
    trim_normals()
    scale=Matrix.Diagonal((1.700/2.057,2.600/3.0608,1.465/1.683,1.))
    normalization=scale @ Matrix.Rotation(math.pi,4,"Z") @ Matrix.Translation((-.0035,-.0205,-.010))
    obj.matrix_world=normalization @ obj.matrix_world
    bpy.context.view_layer.update()
    classify(obj)
    route_faces(obj,slot)
    obj["relay_lods"]=[.86,.24,.062]
    cockpit(bpy.context.scene)
    save_model("Toyota Corolla 1.8",RIDE,path)


if __name__=="__main__":
    prepare(Path(sys.argv[sys.argv.index("--")+1]))
