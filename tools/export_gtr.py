"""Export the supplied GT-R NISMO Blender scene as a three-LOD Apex Relay GLB.

Run Blender with --factory-startup --disable-autoexec -b GTR+35.blend
--python-exit-code 1 --python apex-car-models/tools/export_gtr.py -- car-assets/assets/vehicles/nissan-gtr-r35.glb.
The source textures are packed. SciPy supplies the connected component calculation.
"""
from collections import defaultdict
from pathlib import Path
import sys

import bpy
import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components

sys.path.insert(0,str(Path(__file__).resolve().parent))
from export_mustang import Glb, png


LENGTH, WIDTH, HEIGHT, WHEELBASE, RIDE = 4.681, 1.895, 1.3767, 2.780, .500
FRONT_OVERHANG = .960
FRONT, REAR = LENGTH / 2 - FRONT_OVERHANG, LENGTH / 2 - FRONT_OVERHANG - WHEELBASE
RAW_Y = np.array([-2.3788, -1.3615, 1.4001, 2.3989])
TARGET_Z = np.array([LENGTH / 2, FRONT, REAR, -LENGTH / 2])
X_ORIGIN, Z_FLOOR = -.003, -.0048
X_SCALE = WIDTH / 2.131
Z_SCALE = HEIGHT / (1.3843 - Z_FLOOR)
BODY_LODS = (.42, .082, .024)
WHEEL_LODS = (.24, .055, .018)
BATCH_TRIANGLES = 15000

MATERIALS = {
    "Paint": ((1,1,1),.220,.48),
    "Coated trim": ((.040,.044,.052),.245,.36),
    "Matte grille": ((.030,.032,.035),.61,.12),
    "Satin trim": ((.034,.036,.041),.43,.28),
    "Carbon": ((.55,.58,.64),.25,.25),
    "Carbon matte": ((.48,.51,.56),.48,.18),
    "Gold trim": ((.61,.32,.060),.25,.77),
    "Window": ((.24,.31,.35),.095,0),
    "Head lens": ((.72,.80,.85),.11,0),
    "Head reflector": ((.65,.69,.76),.22,.72),
    "Black light housing": ((.13,.15,.18),.26,.62),
    "Tail lens": ((.54,.018,.009),.23,.04),
    "Tail glass": ((.39,.015,.008),.16,0),
    "Reverse lens": ((.61,.64,.65),.23,.30),
    "Leather": ((.048,.051,.056),.65,.02),
    "Interior trim": ((.030,.032,.036),.29,.21),
    "Brushed alloy": ((.37,.40,.45),.23,.82),
    "Chrome": ((.69,.72,.76),.14,.94),
    "Emblem red": ((.61,.008,.006),.26,.22),
    "Tire": ((.80,.81,.82),.85,.02),
    "Wheel spokes": ((.53,.29,.07),.24,.83),
    "Wheel lips": ((.36,.40,.44),.23,.83),
    "Brake steel": ((.50,.52,.53),.31,.86),
    "Caliper": ((.37,.13,.025),.30,.53),
    "Plate": ((.82,.82,.82),.39,.03),
}
BODY_FINISH = {
    "CarpaintMetallicBlack":"Paint", "CarpaintMetallicDarkGrey":"Black light housing",
    "CarpaintGlossBlack":"Coated trim", "CarpaintMatteBlack":"Matte grille",
    "blackmatt2b":"Satin trim", "mattblack":"Matte grille", "blackglossmat":"Satin trim",
    "CarbonFiberBlack":"Carbon", "CarbonFiberBlackmatte":"Carbon matte",
    "chrome_a":"Chrome", "chrome_b":"Brushed alloy", "goldstripe":"Gold trim",
    "Leather_all":"Leather", "PianoBlack":"Interior trim", "gloassygreyishblackmat":"Black light housing",
    "gloassywhitemat":"Brushed alloy", "whitemat":"Head reflector", "headlight":"Head reflector",
    "PlasticGlassWhite":"Head lens", "PlasticGlassWhitewindshield":"Window",
    "PlasticGlassRed":"Tail glass", "redg":"Tail lens", "taillight":"Tail lens",
    "redlogo":"Emblem red", "redlogob":"Emblem red", "plate":"Plate",
}


def read(collection, property_name, width, dtype=np.float32):
    a = np.empty((len(collection), width), dtype=dtype)
    collection.foreach_get(property_name, a.ravel())
    return a


def source_positions(ob, mesh):
    m = np.asarray(ob.matrix_world, dtype=np.float32)
    return read(mesh.vertices, "co", 3) @ m[:3,:3].T + m[:3,3]


def chassis(points):
    x,y,z = points.T
    return np.column_stack(((x-X_ORIGIN)*X_SCALE, (z-Z_FLOOR)*Z_SCALE-RIDE,
                            np.interp(y, RAW_Y, TARGET_Z)))


def finish_group(source, bounds, middle):
    lo, hi = bounds
    x,y,z = middle
    side = "neg" if x<X_ORIGIN else "pos"
    if source=="PlasticGlassWhitewindshield":
        return ("windshield" if hi[0]-lo[0]>1 else "window_side_"+side), "Window"
    if source=="chrome_b" and lo[1]>.84 and hi[1]<1.80 and hi[0]-lo[0]>1.05 and lo[2]>1.01:
        return "window_rear","Window"
    if source in {"PlasticGlassWhite","headlight","whitemat","CarpaintMetallicDarkGrey","CarpaintGlossBlack"}:
        if y<-1.47 and z>.58 and abs(x)>.48:
            return "headlamp_"+side,BODY_FINISH[source]
        if source=="PlasticGlassWhite" and y>2.20:
            return "body","Reverse lens"
    if source in {"PlasticGlassRed","redg","taillight"} and y>1.80 and abs(x)>.39:
        return "taillamp_"+side,BODY_FINISH[source]
    if lo[1]>-.45 and hi[1]<-.12 and abs(x)>.84 and lo[2]>.81:
        return "mirror_"+side,BODY_FINISH[source]
    if lo[0]>.16 and hi[0]<.52 and lo[1]>-.80 and hi[1]<-.34 and lo[2]>.72 and hi[2]<1.09 and source=="Leather_all":
        return "steering","Leather"
    if source=="CarbonFiberBlack" and hi[0]-lo[0]>1.3 and hi[1]<-.72 and lo[2]>.63:
        return "hood_trim","Carbon"
    if lo[1]>1.82 and lo[2]>1.02:
        return "wing",BODY_FINISH[source]
    if y<-1.83 and hi[2]<.57:
        return "bumper_front",BODY_FINISH[source]
    if y>1.99 and hi[2]<.72 and source!="chrome_a":
        return "bumper_rear",BODY_FINISH[source]
    if source=="chrome_a" and lo[1]>1.84 and hi[2]<.48:
        return "body","Brushed alloy"
    return "body",BODY_FINISH[source]


def classify_body(ob):
    mesh=ob.data
    positions=source_positions(ob,mesh)
    edges=read(mesh.edges,"vertices",2,np.int32)
    _, labels=connected_components(coo_matrix(
        (np.ones(len(edges),np.int8), edges.T),shape=(len(positions),len(positions))).tocsr(),directed=False)
    vertices=read(mesh.loops,"vertex_index",1,np.int32).ravel()
    starts=read(mesh.polygons,"loop_start",1,np.int32).ravel()
    source_slots=read(mesh.polygons,"material_index",1,np.int32).ravel()
    face_groups=labels[vertices[starts]]
    combined=np.column_stack((face_groups,source_slots))
    pairs, packed=np.unique(combined,axis=0,return_inverse=True)
    ordered=np.argsort(labels,kind="stable")
    bounds=np.r_[0,np.flatnonzero(np.diff(labels[ordered]))+1,len(labels)]
    keys, remap = [], []
    for island, slot in pairs:
        points=positions[ordered[bounds[island]:bounds[island+1]]]
        limits=points.min(axis=0),points.max(axis=0)
        key=finish_group(mesh.materials[slot].name, limits, (limits[0]+limits[1])*.5)
        if key not in keys:
            keys.append(key)
        remap.append(keys.index(key))
    for group, material in keys:
        mesh.materials.append(bpy.data.materials.new(f"Apex {group} {material}"))
    mesh.polygons.foreach_set("material_index",np.asarray(remap,dtype=np.int32)[packed]+len(mesh.materials)-len(keys))
    return keys,len(mesh.materials)-len(keys)


def atlas(glb, name):
    image=bpy.data.images[name]
    data=image.packed_file.data
    return glb.texture(data,"image/png" if data.startswith(b"\x89PNG") else "image/jpeg",name)


def materials(glb):
    tire=atlas(glb,"Nissan-GTR-R35-Nismo-001.png")
    brakes=atlas(glb,"Nissan-GTR-R35-Nismo-006.png")
    plate=atlas(glb,"plate.jpg")
    v,u=np.meshgrid(np.arange(128)/16,np.arange(128)/16,indexing="ij")
    across=(np.floor(u)+np.floor(v))%2==0
    fiber=np.where(across,np.cos(u*2*np.pi),np.cos(v*2*np.pi))
    weave=np.where(across,.26,.41)+fiber*.047
    color=np.repeat(np.uint8(np.round(weave[...,None]*255)),3,axis=2)
    carbon=glb.texture(png(color),"image/png","Carbon twill")
    dy,dx=np.gradient(weave)
    relief=np.stack((-dx*.65,dy*.65,np.ones_like(weave)),axis=-1)
    relief/=np.linalg.norm(relief,axis=-1,keepdims=True)
    carbon_normal=glb.texture(png(np.uint8(np.round((relief*.5+.5)*255))),"image/png","Carbon twill normal")
    glb.document["extensionsUsed"]=["KHR_materials_clearcoat","KHR_materials_ior","KHR_materials_transmission"]
    for name,(color,roughness,metallic) in MATERIALS.items():
        pbr={"baseColorFactor":[*color,1],"roughnessFactor":roughness,"metallicFactor":metallic}
        material={"name":name,"pbrMetallicRoughness":pbr}
        if name in {"Paint","Carbon","Coated trim","Gold trim"}:
            material["extensions"]={"KHR_materials_clearcoat":{"clearcoatFactor":.96 if name=="Paint" else .62,
                                                                "clearcoatRoughnessFactor":.12 if name=="Paint" else .22}}
        if name in {"Window","Head lens","Tail glass"}:
            material["doubleSided"]=True
            material["extensions"]={"KHR_materials_transmission":{"transmissionFactor":
                {"Window":.90,"Head lens":.83,"Tail glass":.70}[name]},"KHR_materials_ior":{"ior":1.51}}
        if name.startswith("Carbon"):
            pbr["baseColorTexture"]=carbon
            material["normalTexture"]={**carbon_normal,"scale":.34}
        if name in {"Tire","Brake steel","Plate"}:
            pbr["baseColorTexture"]={"Tire":tire,"Brake steel":brakes,"Plate":plate}[name]
        glb.document["materials"].append(material)


def extract(ob,ratio,transform,part_for):
    mesh=ob.data
    modifier=None
    if ratio<1:
        modifier=ob.modifiers.new("Runtime LOD","DECIMATE")
        modifier.ratio=ratio
        modifier.use_collapse_triangulate=True
    graph=bpy.context.evaluated_depsgraph_get()
    evaluated=ob.evaluated_get(graph)
    actual=evaluated.to_mesh(preserve_all_data_layers=True,depsgraph=graph)
    try:
        actual.calc_loop_triangles()
        coords=source_positions(ob,actual)
        pos,sizes=transform(coords)
        normal=read(actual.corner_normals,"vector",3) @ np.linalg.inv(np.asarray(ob.matrix_world)[:3,:3])
        indices=read(actual.loops,"vertex_index",1,np.int32).reshape(-1)
        normal=normal[:,[0,2,1]]*np.array([1,1,-1])/sizes[indices]
        normal/=np.maximum(np.linalg.norm(normal,axis=1,keepdims=True),1e-10)
        uv_layer=actual.uv_layers.active
        uv=read(uv_layer.data,"uv",2) if uv_layer else np.zeros((len(actual.loops),2),np.float32)
        # Blender's decimator can leave collapsed UV islands with nonfinite corners.
        uv[~np.isfinite(uv).all(axis=1)] = 0.0
        uv[:,1]=1-uv[:,1]
        corners=np.column_stack((pos[indices],normal,uv))
        triangles=read(actual.loop_triangles,"loops",3,np.int32)
        slots=read(actual.loop_triangles,"material_index",1,np.int32).ravel()
        positions=np.round(corners[triangles,:3],5)
        face_normals=np.cross(positions[:,1]-positions[:,0],positions[:,2]-positions[:,0])
        lengths=np.linalg.norm(face_normals,axis=1)
        kept=np.isfinite(lengths)&(lengths>1e-12)
        triangles,slots=triangles[kept],slots[kept]
        face_normals=face_normals[kept]/lengths[kept,None]
        result=defaultdict(list)
        for i in np.unique(slots):
            part=part_for(i)
            using=slots==i
            selected=corners[triangles[using]]
            # A collapse can retain a face while losing one of its split normals.
            corner_normals=selected[:,:,3:6]
            invalid=~np.isfinite(corner_normals).all(axis=2)|(np.linalg.norm(corner_normals,axis=2)<.5)
            selected[:,:,3:6]=np.where(invalid[:,:,None],face_normals[using,None,:],selected[:,:,3:6])
            selected=selected.reshape(-1,8)
            if part[1].startswith("Carbon"):
                axis=np.argmax(abs(selected[:,3:6]),axis=1)
                selected[:,6]=np.where(axis==0,selected[:,2],selected[:,0])/.075
                selected[:,7]=np.where(axis==1,selected[:,2],selected[:,1])/.075
            result[part].append(np.float32(selected))
        return result
    finally:
        evaluated.to_mesh_clear()
        if modifier:
            ob.modifiers.remove(modifier)


def body_transform(points):
    scales=np.abs(np.diff(TARGET_Z)/np.diff(RAW_Y))
    at=np.searchsorted(RAW_Y[1:-1],points[:,1])
    return chassis(points),np.column_stack((np.full(len(points),X_SCALE),np.full(len(points),Z_SCALE),scales[at]))


def wheel_transform(points,center,front):
    radius=(.356 if front else .354)/.360
    width=(.255 if front else .285)/.329
    scales=np.array([width,radius,radius])
    return (points-center)[:,[0,2,1]]*scales*np.array([1,1,-1]),np.tile(scales,(len(points),1))


def export(path):
    body=bpy.data.objects["Body"]
    body_keys,offset=classify_body(body)
    glb=Glb()
    materials(glb)
    numbers={name:i for i,name in enumerate(MATERIALS)}
    for level in range(3):
        batches=extract(body,BODY_LODS[level],body_transform,lambda i:body_keys[i-offset])
        wheels=[o for o in bpy.context.scene.objects if o.name.startswith("Wheel.") and o.type=="MESH"]
        hubs={}
        for ob in wheels:
            source=source_positions(ob,ob.data)
            center=(source.min(axis=0)+source.max(axis=0))*.5
            front=center[1]<0
            index=(0 if front else 2)+(center[0]>0)
            hubs[ob]=(int(index),center,front)
        for ob in bpy.context.scene.objects:
            if ob.type!="MESH" or (ob not in hubs and not ob.name.startswith(("WheelBrake.","Nissan GTR R35 Nismo-"))):
                continue
            if ob in hubs:
                corner,center,front=hubs[ob]
            else:
                corner,center,front=min(hubs.values(),key=lambda hub:np.linalg.norm(np.asarray(ob.matrix_world.translation)-hub[1]))
            caliper=ob.name.startswith("WheelBrake.")
            label=("brake" if caliper else "wheel")+str(corner)
            def wheel_material(i):
                name=ob.data.materials[i].name
                return label, ("Caliper" if caliper else {"tirerubber":"Tire","CarpaintMetallicGoldenYellow":
                    "Wheel spokes","chrome_a":"Wheel lips","blackglossmat":"Wheel lips","disc":"Brake steel"}[name])
            parts=extract(ob,WHEEL_LODS[level] if ob in hubs else (1,.82,.49)[level],
                          lambda p:wheel_transform(p,center,front),wheel_material)
            for key, rows in parts.items():
                batches[key].extend(rows)
        groups=defaultdict(list)
        steering_pivot=chassis(np.array([[.352,-.537,.912]]))[0]
        total=0
        for (group,finish), segments in sorted(batches.items()):
            full=np.concatenate(segments)
            if group=="steering":
                full[:,:3]-=steering_pivot
            for first in range(0,len(full),BATCH_TRIANGLES*3):
                data=np.round(full[first:first+BATCH_TRIANGLES*3],5)
                keys=np.ascontiguousarray(data).view(np.dtype((np.void,data.dtype.itemsize*8))).reshape(-1)
                _, chosen, indices=np.unique(keys,return_index=True,return_inverse=True)
                unique=data[chosen]
                groups[group].append({
                    "attributes":{"POSITION":glb.accessor(unique[:,:3],3,5126,True),
                                  "NORMAL":glb.accessor(unique[:,3:6],3,5126),
                                  "TEXCOORD_0":glb.accessor(unique[:,6:8],2,5126)},
                    "indices":glb.accessor(indices,1,5123),"material":numbers[finish]})
                total+=len(indices)//3
        for group,primitives in groups.items():
            glb.mesh(f"LOD{level}/{group}",primitives,steering_pivot.tolist() if group=="steering" else None)
        print(f"LOD {level}: {total:,} triangles in {sum(len(parts) for parts in groups.values())} batches",flush=True)
    glb.save(path)
    print(f"{path}: {path.stat().st_size:,} bytes")


if __name__=="__main__":
    export(Path(sys.argv[sys.argv.index("--")+1]).resolve())
