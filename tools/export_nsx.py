"""Export the supplied Acura+NSX.blend to an Apex Relay vehicle with three detail levels."""

from collections import defaultdict
from math import cos, pi, sin
from pathlib import Path
import sys

import bpy
import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components

sys.path.insert(0, str(Path(__file__).resolve().parent))
from export_gtr import BATCH_TRIANGLES, atlas, extract, read, source_positions
from export_mustang import Cabin, Glb, Primitive, png


LENGTH, WIDTH, HEIGHT, WHEELBASE, RIDE = 4.470, 1.939, 1.215, 2.630, .465
FRONT = LENGTH / 2 - .957
SOURCE_STATIONS = np.array([-2.46406, -1.52860, 1.11205, 1.97524])
RUNTIME_STATIONS = np.array([LENGTH / 2, FRONT, FRONT - WHEELBASE, -LENGTH / 2])
X_ORIGIN, GROUND = .0003, .00036
X_SCALE = WIDTH / 1.9666
Y_SCALE = HEIGHT / (1.2182 - GROUND)
TIRE_RADIUS, TIRE_WIDTH = (.327, .3455), (.245, .305)
BRAKE_RADIUS = (.18415, .18035)
BODY_LODS, WHEEL_LODS = (.43, .106, .036), (.24, .061, .022)
WHEELS = ("FRT", "FLT", "BRT", "BLT")
STEERING_RAW = (.4055, -.5128, .7596)
TACHOMETER_RAW = (.405, -.686, .845)

MATERIALS = {
    "Paint": ((1,1,1), .217, .34),
    "Carbon roof": ((.57,.60,.65), .258, .23),
    "Gloss trim": ((.023,.024,.027), .225, .28),
    "Satin trim": ((.029,.031,.034), .48, .15),
    "Matte grille": ((.025,.027,.030), .62, .15),
    "Perforated grille": ((.036,.039,.043), .54, .33),
    "Chrome": ((.70,.73,.77), .175, .91),
    "Mirror": ((.75,.80,.85), .088, .95),
    "Window": ((.24,.30,.34), .095, .0),
    "Head lens": ((.78,.82,.86), .10, .0),
    "Head reflector": ((.72,.76,.80), .18, .80),
    "Daytime ring": ((.69,.75,.80), .26, .03),
    "Amber lens": ((.62,.23,.016), .26, .06),
    "Tail lens": ((.50,.009,.006), .23, .03),
    "Tail glass": ((.48,.028,.018), .15, .0),
    "Stop lens": ((.41,.006,.003), .24, .04),
    "Reverse lens": ((.61,.64,.67), .22, .14),
    "Red reflector": ((.26,.013,.008), .25, .10),
    "Tire": ((.032,.034,.036), .83, .01),
    "Wheel spokes": ((.155,.171,.187), .285, .87),
    "Wheel fasteners": ((.35,.38,.42), .27, .88),
    "Brake steel": ((.62,.64,.67), .36, .86),
    "Caliper": ((.12,.14,.16), .31, .45),
    "Emblem": ((.72,.73,.75), .34, .24),
    "Engine cover": ((.66,.68,.71), .40, .52),
    "Vinyl": ((.038,.040,.044), .64, .02),
    "Instrument face": ((.011,.016,.024), .35, .02),
    "Gauge ticks": ((.49,.72,.83), .38, .02),
    "Gauge needles": ((.88,.038,.020), .36, .03),
    "Display blue": ((.072,.22,.33), .32, .03),
}
BODY_FINISH = {
    "blacka": "Satin trim", "Blackb": "Gloss trim", "blackc": "Matte grille",
    "body": "Paint", "brakes": "Brake steel", "chrome": "Chrome", "grey": "Wheel fasteners",
    "white": "Emblem", "grid": "Perforated grille", "engine": "Engine cover",
    "glass": "Head lens", "sidemirror": "Mirror", "glassb": "Window",
    "orangeheadlightglass": "Amber lens", "taillight": "Tail lens", "rearglass": "Tail glass",
    "interior": "Vinyl", "Leatherint": "Vinyl",
}
WHEEL_FINISH = {"rims": "Wheel spokes", "Blackb": "Tire", "grey": "Wheel fasteners", "chrome": "Chrome"}


def chassis(points):
    x, y, z = points.T
    lateral = x - X_ORIGIN
    mirror_start = .9833
    mirror_scale = (2.217 / 2 - WIDTH / 2) / (1.14184 - mirror_start)
    outer = np.abs(lateral) > mirror_start
    x_size = np.where(outer, mirror_scale, X_SCALE)
    x = np.where(outer, np.sign(lateral) * (WIDTH / 2 + (np.abs(lateral) - mirror_start) * mirror_scale),
                 lateral * X_SCALE)
    longitudinal_scale = np.abs(np.diff(RUNTIME_STATIONS) / np.diff(SOURCE_STATIONS))
    z_size = longitudinal_scale[np.searchsorted(SOURCE_STATIONS[1:-1], y)]
    return (np.column_stack((x, (z-GROUND)*Y_SCALE-RIDE, np.interp(y,SOURCE_STATIONS,RUNTIME_STATIONS))),
            np.column_stack((x_size, np.full(len(x),Y_SCALE), z_size)))


def chassis_point(point):
    return chassis(np.array([point]))[0][0]


def wheel_coordinates(points, center, scales):
    return (points-center)[:,[0,2,1]] * scales * (1,1,-1), np.tile(scales,(len(points),1))


def group_body(source, lo, hi, hubs):
    x, y, z = (lo + hi) * .5
    width = hi[0] - lo[0]
    side = "neg" if x<X_ORIGIN else "pos"
    finish = BODY_FINISH[source]
    if source=="glassb":
        if y<-.60 and width>1.3:
            return "windshield", "Window"
        if abs(x)>.60:
            return "window_side_"+side, "Window"
        if hi[1]-lo[1]>.25:
            return "window_rear", "Window"
        return "cabin", "Window"
    if source in {"blacka","white","brakes","grey"} and abs(x)>.73 and width<.17 and z<.53 and hi[2]<.61:
        corner=min(hubs,key=lambda i:np.linalg.norm(hubs[i]-((lo+hi)*.5)))
        if abs(y-hubs[corner][1])<.255:
            if source=="brakes":
                return f"wheel{corner}", "Brake steel"
            return f"brake{corner}", "Emblem" if source=="white" else "Caliper"
    if lo[1]>-.96 and hi[1]<-.65 and abs(x)>.90 and lo[2]>.79:
        return "mirror_"+side, "Gloss trim" if source=="glass" else finish
    if source=="blacka" and lo[2]>1.13 and width>1:
        return "body", "Carbon roof"
    if source=="Leatherint" and lo[0]>.19 and hi[0]<.62 and lo[1]>-.85 and hi[1]<-.42 and z>.65:
        return "steering", "Vinyl"
    if source=="taillight" and lo[2]>1.16:
        return "body", "Stop lens"
    if y<-1.82 and z>.47 and abs(x)>.47 and source in {"glass","chrome","blacka","Blackb","orangeheadlightglass"}:
        if source=="glass":
            finish="Head lens" if width>.18 else "Daytime ring"
        if source=="chrome":
            finish="Head reflector"
        return "headlamp_"+side, finish
    if y>1.50 and z>.675 and source in {"glass","rearglass","taillight","blacka","Blackb","chrome"}:
        if abs(x)>.39:
            if source=="glass":
                finish="Reverse lens" if width<.165 and abs(x)<.57 else "Tail glass"
            return "taillamp_"+side, finish
        if width>.8:
            return "rear_deck", "Tail lens" if source=="taillight" else "Tail glass" if source in {"glass","rearglass"} else finish
    if source=="rearglass" and hi[2]<.63:
        return "bumper_rear","Red reflector"
    if source=="body" and width>1.6 and hi[1]<-1.10 and lo[2]>.51:
        return "hood_trim", finish
    if source=="body" and lo[1]>1.10 and lo[2]>.85:
        return "rear_deck", finish
    if lo[1]<-1.86 and y<-1.78 and hi[2]<.60:
        return "bumper_front", finish
    if lo[1]>1.34 and hi[2]<.89 and (z<.51 or source=="body"):
        return "bumper_rear", finish
    if source=="body" and abs(x)>.88 and lo[1]<-.94 and hi[2]<.38:
        return "skirt_"+side, finish
    return "body", finish


def classify_body(ob, hubs):
    mesh=ob.data
    mesh.calc_loop_triangles()
    points, welded=np.unique(np.round(source_positions(ob,mesh),4),axis=0,return_inverse=True)
    triangles=welded[read(mesh.loop_triangles,"vertices",3,np.int32)]
    polygon=read(mesh.loop_triangles,"polygon_index",1,np.int32).ravel()
    slots=read(mesh.loop_triangles,"material_index",1,np.int32).ravel()
    output=np.empty(len(mesh.polygons),np.int32)
    groups={}
    original=[material.name for material in mesh.materials]
    for slot in np.unique(slots):
        used=slots==slot
        local=triangles[used]
        vertices, inverse=np.unique(local,return_inverse=True)
        local=inverse.reshape(-1,3)
        graph=coo_matrix((np.ones(local.size,np.uint8),(local.ravel(),np.roll(local,1,axis=1).ravel())),
                         shape=(len(vertices),len(vertices))).tocsr()
        count, labels=connected_components(graph,directed=False)
        lo=np.full((count,3),np.inf)
        hi=np.full((count,3),-np.inf)
        np.minimum.at(lo,labels,points[vertices])
        np.maximum.at(hi,labels,points[vertices])
        indexes=[]
        for lower,upper in zip(lo,hi):
            key=group_body(original[slot],lower,upper,hubs)
            if key not in groups:
                groups[key]=len(mesh.materials)
                mesh.materials.append(bpy.data.materials.new("Apex "+" ".join(key)))
            indexes.append(groups[key])
        output[polygon[used]]=np.asarray(indexes,np.int32)[labels[local[:,0]]]
    mesh.polygons.foreach_set("material_index", output)
    return {slot:key for key,slot in groups.items()}


def materials(glb):
    brakes=atlas(glb,"brakedisk.jpg")
    engine=atlas(glb,"engine.jpg")
    opacity=bpy.data.images["holes_opacity.jpg"]
    pixels=np.empty(opacity.size[0]*opacity.size[1]*4,dtype=np.float32)
    opacity.pixels.foreach_get(pixels)
    mask=pixels.reshape(opacity.size[1],opacity.size[0],4)[::-1,:,0]
    grille=np.full((*mask.shape,4),255,dtype=np.uint8)
    grille[:,:,3]=np.uint8(np.round(mask*255))
    grille=glb.texture(png(grille),"image/png","Acura intake mesh")

    y,x=(np.indices((128,128))+.5)/16
    fibers=(np.floor(x)+np.floor(y)//2)%2==0
    sheen=np.where(fibers,.29,.35)+.035*np.cos(np.where(fibers,x,y)*2*pi)
    carbon=np.uint8(np.round(np.repeat(sheen[...,None],3,axis=2)*255))
    carbon=glb.texture(png(carbon),"image/png","Acura roof twill")
    dy,dx=np.gradient(sheen)
    normal=np.stack((-dx*.65,dy*.65,np.ones_like(sheen)),axis=-1)
    normal/=np.linalg.norm(normal,axis=-1,keepdims=True)
    relief=glb.texture(png(np.uint8(np.round((normal*.5+.5)*255))),"image/png","Acura roof twill normals")
    textures={"Brake steel":brakes, "Engine cover":engine, "Perforated grille":grille, "Carbon roof":carbon}
    glb.document["extensionsUsed"]=["KHR_materials_clearcoat","KHR_materials_ior","KHR_materials_transmission",
                                    "KHR_materials_emissive_strength"]
    for name,(color,roughness,metallic) in MATERIALS.items():
        pbr={"baseColorFactor":[*color,1],"roughnessFactor":roughness,"metallicFactor":metallic}
        material={"name":name,"pbrMetallicRoughness":pbr}
        if name in textures:
            pbr["baseColorTexture"]=textures[name]
        if name in {"Paint","Carbon roof","Gloss trim"}:
            material["extensions"]={"KHR_materials_clearcoat":{
                "clearcoatFactor":.91 if name=="Paint" else .62, "clearcoatRoughnessFactor":.166}}
        if name=="Carbon roof":
            material["normalTexture"]=relief
        if name=="Perforated grille":
            material.update(alphaMode="MASK",alphaCutoff=.56,doubleSided=True)
        if name in {"Window","Head lens","Tail glass"}:
            material["doubleSided"]=True
            material["extensions"]={"KHR_materials_transmission":{"transmissionFactor":
                {"Window":.90,"Head lens":.88,"Tail glass":.68}[name]}, "KHR_materials_ior":{"ior":1.50}}
        if name in {"Gauge ticks","Gauge needles","Display blue","Daytime ring"}:
            strength={"Gauge ticks":.60,"Gauge needles":.56,"Display blue":.90,"Daytime ring":.34}[name]
            material["emissiveFactor"]=list(color)
            material["extensions"]={"KHR_materials_emissive_strength":{"emissiveStrength":strength}}
        glb.document["materials"].append(material)


def instrument_panel(parts, level):
    cabin=Cabin(parts,3-level)
    x,y,z=chassis_point(TACHOMETER_RAW)
    cabin.box("Instrument face",(x,y,z+.004),(.302,.143,.013),.020)
    if level==2:
        return
    cabin.cylinder("Instrument face",(x,y,z-.006),.067,.006)
    for i in range(25):
        angle=pi*(-.25+1.5*i/24)
        radius=.060
        name="Gauge needles" if i>=22 else "Gauge ticks"
        length=.009 if i%4==0 else .0045
        cabin.box(name,(x+cos(angle)*radius,y+sin(angle)*radius,z-.010),
                  (length,.002,.0016),.0004,rotation=angle)
    cabin.box("Gauge needles",(.024,0,-.013),(.058,.0028,.003),.0007,group="tachometer")
    for side in (-1,1):
        cabin.box("Display blue",(x+side*.100,y-.010,z-.007),(.048,.025,.002),.004)
        for row in range(3):
            cabin.box("Gauge ticks",(x+side*.100,y+.023+row*.008,z-.007),(.030,.0015,.002),.0005)


def append_batch(glb, data, material):
    data=np.round(data,5)
    keys=np.ascontiguousarray(data).view(np.dtype((np.void,data.dtype.itemsize*8))).reshape(-1)
    _,chosen,indices=np.unique(keys,return_index=True,return_inverse=True)
    unique=data[chosen]
    return {"attributes":{"POSITION":glb.accessor(unique[:,:3],3,5126,True),
                          "NORMAL":glb.accessor(unique[:,3:6],3,5126),
                          "TEXCOORD_0":glb.accessor(unique[:,6:8],2,5126)},
            "indices":glb.accessor(indices,1,5123),"material":material}


def export(path):
    body=bpy.data.objects["Body"]
    wheels=[bpy.data.objects[name] for name in WHEELS]
    hubs={}
    wheel_scales={}
    for i,ob in enumerate(wheels):
        points=source_positions(ob,ob.data)
        lower,upper=points.min(axis=0),points.max(axis=0)
        hubs[i]=(lower+upper)*.5
        axle=i//2
        wheel_scales[i]=np.array([TIRE_WIDTH[axle]/(upper[0]-lower[0]),
                                 TIRE_RADIUS[axle]*2/(upper[2]-lower[2]),
                                 TIRE_RADIUS[axle]*2/(upper[1]-lower[1])])
    groups=classify_body(body,hubs)
    glb=Glb()
    materials(glb)
    numbers={name:i for i,name in enumerate(MATERIALS)}
    for level in range(3):
        geometry=extract(body,BODY_LODS[level],chassis,groups.__getitem__)
        for (group,finish),segments in geometry.items():
            if group.startswith(("wheel","brake")) and group[-1].isdigit():
                i=int(group[-1])
                axle=i//2
                hub=chassis_point(hubs[i])
                scale=np.array([wheel_scales[i][0]/X_SCALE,
                                BRAKE_RADIUS[axle]/(.189 if axle==0 else .191),
                                BRAKE_RADIUS[axle]/(.189 if axle==0 else .191)])
                for rows in segments:
                    rows[:,:3]=(rows[:,:3]-hub)*scale
                    rows[:,3:6]/=scale
                    rows[:,3:6]/=np.linalg.norm(rows[:,3:6],axis=1,keepdims=True)
        for i,ob in enumerate(wheels):
            batches=extract(ob,WHEEL_LODS[level],lambda pts:wheel_coordinates(pts,hubs[i],wheel_scales[i]),
                            lambda slot:(f"wheel{i}",WHEEL_FINISH[ob.data.materials[slot].name]))
            for key,segments in batches.items():
                geometry[key].extend(segments)

        tuning={"steering":chassis_point(STEERING_RAW),"tachometer":chassis_point(TACHOMETER_RAW)}
        meshes=defaultdict(list)
        triangles=0
        for (group,finish),segments in sorted(geometry.items()):
            full=np.concatenate(segments)
            if group=="steering":
                full[:,:3]-=tuning[group]
            for first in range(0,len(full),BATCH_TRIANGLES*3):
                data=full[first:first+BATCH_TRIANGLES*3]
                meshes[group].append(append_batch(glb,data,numbers[finish]))
                triangles+=len(data)//3
        cabin=defaultdict(lambda:defaultdict(Primitive))
        instrument_panel(cabin,level)
        for group,finishes in cabin.items():
            for name,part in finishes.items():
                meshes[group].append(part.append(glb,numbers[name]))
                triangles+=len(part.indices)//3
        for group,primitives in meshes.items():
            pivot=tuning.get(group)
            glb.mesh(f"LOD{level}/{group}",primitives,tuple(pivot) if pivot is not None else None)
        print(f"LOD {level}: {triangles:,} triangles in {sum(len(parts) for parts in meshes.values())} batches",flush=True)
    glb.save(path)
    print(f"{path}: {path.stat().st_size:,} bytes")


if __name__=="__main__":
    export(Path(sys.argv[sys.argv.index("--")+1]).resolve())
