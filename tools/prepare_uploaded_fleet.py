"""Fit an uploaded Blender car into the Apex Relay authoring and runtime formats."""
import argparse
from collections import defaultdict
from fnmatch import fnmatchcase
import json
from math import cos, sin, tau
from pathlib import Path
import sys

import bpy
import bmesh
import numpy as np
from mathutils import Matrix, Vector
from mathutils.bvhtree import BVHTree

HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE))
from fleet_sources import source_for
# From the checked-out apex-car-models submodule.
from export_gtr import read, source_positions
from export_vehicle import export
from model_vehicle import composite_collection, keep_objects, make_finishes, save_model, trim_normals
from fleet_detail import Components, add_cockpit, wheels


def matches(name,patterns):
    return any(fnmatchcase(name,p) for p in patterns)


def cases(config):
    if config.id=="lumen-s4":
        return {"paint":"Paint","glass":"Window","black":"Grille inlet","chrome":"Chrome","red":"Tail lens"}
    if config.id=="camaro-v8":
        return {"Material.003":"Head lens","Material.004":"Paint","Material.005":"Grille inlet",
                "Material.006":"Coated trim","Material.007":"Tail lens","Material.008":"Reverse lens",
                "Material.009":"Chrome","Material.010":"Window"}
    if config.id.startswith("solstice-"):
        return {"carbodymat":"Paint","carpainrt":"Paint","glassmat.001":"Window","redlamps":"Tail lens",
                "lights":"Head reflector","lens":"Head lens","gray plastic":"Coated trim",
                "rims":"Chrome","front grill":"Grille inlet","rear plate":"Coated trim",
                "empty":"Undertray","emptyblack":"Grille inlet","lenses":"Head lens","lamps":"Head reflector",
                "dir.light":"Indicator lens","slamps":"Head lens","glass":"Chrome"}
    if config.id=="vesper-r":
        return {"Material.014":"Window","Material.006":"Chrome","Material.013":"Paint",
                "Material.015":"Tail lens","Material.002":"Head lens","Material.019":"Coated trim",
                "Material.020":"Grille"}
    if config.id=="caldera-r":
        return {"Rim Paint":"Paint","Glass Gradient":"Window","Basic Glass.001":"Head lens",
                "Glass Taillight":"Tail glass","Master Glass":"Tail glass","Material.011":"Tail lens",
                "Material.016":"Tail lens","Material.017":"Reverse lens","emiision":"Daytime ring",
                " lihjt panel":"Head reflector","Material.006":"Chrome","Material.005":"Grille",
                "Material.009":"Head reflector","Material.008":"Head lens",
                "Material.018":"Undertray","Material.004":"Paint","Material.012":"Window"}
    if config.id=="meridian-r6":
        return {"glass_1":"Window","glass _2":"Window","light":"Head lens","light ":"Head lens",
                "light_01":"Head reflector","light_02":"Tail lens","Black glass ":"Window",
                "Glass_light_2":"Tail glass","Dashboard":"Soft dash","Wheels":"Tire","Black":"Coated trim"}
    return {}


def material_class(config,obj,source):
    names=cases(config)
    if source in names: return names[source]
    material=source.strip().lower()
    name=obj.strip().lower()
    text=material+" "+name
    if config.id=="aster-gts":
        if "transpearant" in material:
            return "Window"
        if "glass tailights" in material:
            # The source reuses its lens material name at both ends.
            return "Head lens" if name in {"plane.015","plane.033"} or name.startswith("circle") else "Tail lens"
        if "automotive led" in material:
            return "Daytime ring" if name in {"plane.033","circle.003"} else "Tail lens"
        if name=="honeycomb" or name=="plane.037":
            return "Grille inlet"
        if name=="plane.083":
            return "Mirror" if "chrome" in material else "Paint"
        if "black" in material or "plastic" in material or material=="material.017":
            return "Coated trim"
        if "chrome" in material:
            return "Satin alloy"
        if "paint" in material:
            return "Paint"
    if "interior" in text or "salon" in name:
        if "dash" in text: return "Soft dash"
        if "seat" in text: return "Black leather"
        if "steering" in text: return "Steering rim"
        return "Cabin graphite"
    if "turnsignal" in text or "indicator" in text: return "Amber reflector"
    if "reverse" in text: return "Reverse lens"
    if any(w in text for w in ("taillight","tailglass","tail lens","backlight","rear bulb","rear glass")):
        if "rear glass" in text and "velora" not in config.id: return "Window"
        return "Tail lens"
    if "front bulb emission" in material or "daytime" in material: return "Daytime ring"
    if any(w in text for w in ("headlight","frontlight","front glass","head lens")):
        return "Head lens"
    if any(w in text for w in ("window","windsheild","windshield","glass_rear","doorglass","glass_clean")):return "Window"
    if any(w in text for w in ("mirror","mirrior")):
        return "Mirror" if "paint" not in material else "Paint"
    if any(w in text for w in ("grill","metalmesh","radiator","setka")):
        return "Grille"
    if any(w in text for w in ("undertray","void","suspension","bottom","door_inner","doorcard")):
        return "Undertray"
    if any(w in text for w in ("chrome","steel","exhaust","metal")):return "Chrome"
    if "plastic" in text or "rubber" in text or "carbon" in text or "trim" in text:
        return "Carbon weave" if "carbon" in text else "Coated trim"
    if "whitestripe" in material: return "Pearl stripe"
    if material in ("paint2","base colour.002","base colour.003"):return "Coated trim"
    if any(w in text for w in ("paint","body","cartexture","basecolour","base colour","hood","back side","door")):
        return "Paint"
    if config.id=="vesper-r":
        return "Coated trim" if name in ("plane.003","plane.016") else "Paint"
    return "Coated trim"


ASTER_PAINT_PANELS = {"Plane.035", "Plane.018", "Plane.002", "Plane.003"}


def fair_aster_panels(objects):
    for obj in objects:
        if obj.name not in ASTER_PAINT_PANELS:
            continue
        edit=bmesh.new()
        edit.from_mesh(obj.data)
        bmesh.ops.remove_doubles(edit,verts=list(edit.verts),dist=.00015)
        edit.normal_update()
        crease=edit.edges.layers.float.get("crease_edge") or edit.edges.layers.float.new("crease_edge")
        for edge in edit.edges:
            if not edge.is_manifold:
                # The open edges mate with glazing, bumper trim and wheel wells.
                edge[crease]=1.
            elif edge.calc_face_angle(0.)>.94:
                edge[crease]=.36
        edit.to_mesh(obj.data)
        edit.free()
        obj.data.update()
        surface=obj.modifiers.new("Paint panel curvature","SUBSURF")
        surface.levels=2


def normalized_objects(config):
    objects=[o for o in bpy.data.objects if o.type in ("MESH","CURVE","SURFACE") and
             not o.hide_render and not matches(o.name,config.omit) and
             (not config.select or matches(o.name,config.select))]
    if not objects or bpy.data.objects.get(config.anchor) not in objects:
        raise ValueError(f"{config.filename} is missing the reference body {config.anchor}")
    for obj in objects:
        for modifier in obj.modifiers:
            if config.id=="lumen-s4" and modifier.type=="SUBSURF":
                modifier.levels=4
                continue
            if config.id=="camaro-v8" and modifier.type=="NODES":
                # Skip legacy shader node modifiers introduced by the version conversion.
                modifier.show_viewport=False
            if modifier.type=="SUBSURF":
                # Keep the source bevelled panels and avoid evaluating multi-million-face display meshes.
                modifier.levels=min(1 if len(obj.data.polygons)>900 or config.id=="cipher-gt" else 2,modifier.levels)
    if config.id=="aster-gts":
        fair_aster_panels(objects)
    bpy.context.view_layer.update()
    graph=bpy.context.evaluated_depsgraph_get()
    rotation=np.asarray(Matrix.Rotation(config.turn,3,"Z"),dtype=np.float32)
    sources=[]
    for obj in objects:
        ev=obj.evaluated_get(graph)
        mesh=bpy.data.meshes.new_from_object(ev,preserve_all_data_layers=True,depsgraph=graph)
        if mesh.polygons:
            points=source_positions(ev,mesh)@rotation.T
            sources.append((obj.name,mesh,points))
        else:
            bpy.data.meshes.remove(mesh)
    if not sources:raise ValueError(f"Empty car {config.filename}")
    points=np.concatenate([p for _,_,p in sources],axis=0)
    lo,hi=np.min(points,0),np.max(points,0)
    if config.id in ("cipher-gt","solstice-r","solstice-gt"):
        # The source bound includes door mirrors. Use the fender width for physics.
        width_points=points[points[:,2]<.76]
        raw_width=np.ptp(width_points[:,0])
    else:
        raw_width=max(hi[0]-config.side,config.side-lo[0])*2.
    length,width,height=config.size
    wheelbase=config.axle
    # Fit the two axles and hood/trunk lengths independently, preserving the proportions around each wheel arch.
    yr=hi[1]-lo[1]
    raw_wb=config.rear-config.front
    if not .40<raw_wb/yr<.80:
        raise ValueError(f"Unusable measured wheelbase for {config.filename}")
    excess=length-wheelbase
    overhang=float(excess*(config.front-lo[1])/(yr-raw_wb))
    dest_front=-length*.5+overhang
    dest_rear=dest_front+wheelbase
    breaks=(float(lo[1]),config.front,config.rear,float(hi[1]))
    normalized=(-length*.5,dest_front,dest_rear,length*.5)
    sz=height/(float(hi[2])-config.ground)
    bpy.context.view_layer.update()
    keep_objects([])
    collection=composite_collection("Imported chassis panels")
    result=[]
    for name,mesh,raw in sources:
        verts=np.column_stack(((raw[:,0]-config.side)*width/raw_width,
                              np.interp(raw[:,1],breaks,normalized),
                              (raw[:,2]-config.ground)*sz)).astype("f4")
        verts[:,2]=np.maximum(verts[:,2],.013)
        mesh.vertices.foreach_set("co",verts.ravel())
        mesh.update()
        obj=bpy.data.objects.new(name,mesh)
        collection.objects.link(obj)
        result.append(obj)
    bpy.context.view_layer.update()
    print("FIT",config.label,"source",lo,hi,"contact",dest_front,dest_rear,"overhang",overhang,flush=True)
    return result,(dest_front,dest_rear,overhang)


def cut_embedded_wheels(obj,config,stations):
    mesh=obj.data
    points=read(mesh.vertices,"co",3)
    # Connectivity avoids trimming the contiguous fender and its bevel at the wheel well.
    groups=list(range(len(points)))
    def root(index):
        while groups[index]!=index:
            groups[index]=groups[groups[index]]
            index=groups[index]
        return index
    for v,w in read(mesh.edges,"vertices",2,np.int32):
        v,w=root(int(v)),root(int(w))
        if v!=w:groups[w]=v
    ids=np.array([root(i) for i in range(len(points))],np.int32)
    order=np.argsort(ids,kind="stable")
    at=np.flatnonzero(np.diff(ids[order]))+1
    remove=np.zeros(len(points),dtype=bool)
    for indices in np.split(order,at):
        verts=points[indices]
        lo,hi=verts.min(0),verts.max(0)
        mid=(lo+hi)*.5
        width,length,height=hi-lo
        near_axle=min(abs(mid[1]-s) for s in stations[:2])
        if abs(mid[0])>config.size[1]*.33 and near_axle<.345 and mid[2]<.52 and width<.41 and length<.84 and height<.85:
            remove[indices]=True
    if remove.any():
        edit=bmesh.new()
        edit.from_mesh(mesh)
        edit.verts.ensure_lookup_table()
        bmesh.ops.delete(edit,geom=[edit.verts[int(i)] for i in np.flatnonzero(remove)],context="VERTS")
        edit.to_mesh(mesh)
        edit.free()
        mesh.update()


def extract_atlas(obj):
    m=obj.data.materials[0]
    image=next((x.image for x in m.node_tree.nodes
                if x.type=="TEX_IMAGE" and x.image and x.image.name.startswith("base_color_texture")),None)
    uv=obj.data.uv_layers.active
    if image is None or uv is None:
        raise ValueError("The sports coupé needs its packed body atlas")
    image.scale(512,512)
    data=np.empty(512*512*4,dtype=np.float32)
    image.pixels.foreach_get(data)
    uvcoords=read(uv.data,"uv",2)
    counts=read(obj.data.polygons,"loop_total",1,np.int32).ravel()
    start=np.r_[0,np.cumsum(counts[:-1])]
    mids=np.add.reduceat(uvcoords,start,axis=0)/counts[:,None]
    tile=np.floor((mids%1.)*512).astype(np.int32)%512
    return data.reshape(512,512,4)[tile[:,1],tile[:,0],:3]


def classify(config,obj,stations):
    mesh=obj.data
    name=obj.name
    lower=name.lower()
    names=[m.name if m else "" for m in mesh.materials]
    center=read(mesh.polygons,"center",3)
    normal=read(mesh.polygons,"normal",3)
    slots=read(mesh.polygons,"material_index",1,np.int32).ravel()
    chosen=np.empty(len(center),dtype=np.int32)
    atlas=extract_atlas(obj) if config.id=="cipher-gt" else None
    original_materials=[material_class(config,name,m) for m in names] or [material_class(config,name,"")]
    length,width,height=config.size
    cockpit={"windshield":[],"side_glass":[],"window_rear":[]}
    key_ids={}
    pair={}
    mesh.materials.clear()
    for i,((x,y,z),(nx,ny,nz)) in enumerate(zip(center,normal)):
        m=names[slots[i]] if slots[i]<len(names) else ""
        finish=original_materials[slots[i]] if slots[i]<len(original_materials) else "Coated trim"
        front=y<-.31*length
        rear=y>.306*length
        if config.id=="velora-gt" and name=="front glass.003":
            # "front glass" also names the combined source object. Route its individual source slots.
            s=m.lower().strip()
            if "window" in s:
                finish="Window"
            elif "rear glass" in s or "rear bulb" in s:
                finish="Tail lens"
            elif "front glass" in s:
                finish="Head lens"
            elif "bulb" in s:
                finish="Daytime ring"
            elif "base colour" in s or "basecolour" in s or s=="body":
                finish="Paint"
            else:
                finish="Coated trim"
        if atlas is not None:
            r,g,b=atlas[i]
            bright=max(r,g,b)
            red=r>g*1.41 and r>b*1.29 and r>.062
            if red and not (rear and z<height*.69 and abs(x)>.31*width):
                finish="Paint"
            elif rear and red and z>.37*height:
                finish="Tail lens"
            elif front and z>.37*height and abs(x)>.26*width and (bright>.54 or not red):
                finish="Head lens"
            elif z>height*.55 and abs(y)<length*.32 and bright<.23 and not red:
                finish="Window"
            elif bright>.29 and not red:
                finish="Satin alloy"
            else:
                finish="Coated trim"
        if lower.startswith("steering"):
            part="steering"
        elif finish=="Steering rim":
            part="steering"
        elif finish in ("Cabin graphite","Black leather","Seat cloth","Soft dash"):
            part="cabin"
        elif finish=="Window" and (front or rear) and z<height*.73:
            part="headlamp" if front else "taillamp"
            finish="Head lens" if front else "Tail glass"
        elif finish=="Window":
            if config.id=="aster-gts":
                if name=="Plane.022" or y>length*.255 and abs(nx)<.64:
                    part="window_rear"
                elif abs(nx)>.60:
                    part="side_glass"
                elif z>height*.92 and abs(nz)>.87:
                    part="window_roof"
                else:
                    part="windshield"
            elif "windshield" in lower or lower=="windsheild" or "glass_1" in lower or m.startswith("WindShield"):
                part="windshield"
            elif "door" in lower or m.startswith("Windows") and abs(nx)>.47 or abs(nx)>.53:
                part="side_glass"
            elif abs(nz)>.92 and abs(y)<length*.15 and z>height*.924:
                part="window_roof"
            elif "rear" in lower or y>length*.09:
                part="window_rear"
            else:
                part="windshield"
            if part in cockpit:cockpit[part].append((float(x),float(y),float(z)))
        elif finish in ("Head lens","Head reflector","Daytime ring") and front:
            part="headlamp"
        elif finish in ("Tail lens","Tail glass","Reverse lens","Amber reflector") and rear:
            part="taillamp"
        elif "wing" in lower or "spoiler" in lower or name=="Plane.014" and config.id=="velora-gt":
            part="wing"
        elif "mirro" in lower or "mirrio" in lower or (config.id=="aster-gts" and name=="Plane.083"):
            part="mirror"
        elif "exhaust" in lower or "truba" in lower:
            part="exhaust"
        elif front and z<height*.57 and finish not in ("Window","Tire"):
            part="bumper_front"
        elif rear and z<height*.61:
            part="bumper_rear"
        elif "skirt" in lower:
            part="skirt"
        elif y<-length*.18 and abs(x)<width*.37 and z>height*.49 and finish=="Paint":
            part="hood_trim"
        elif y>length*.29 and z>height*.51 and finish=="Paint":
            part="rear_deck"
        else:
            part="body"
        if finish=="Head lens" and part=="body":
            finish="Coated trim"
        if (part,finish) not in key_ids:
            key_ids[part,finish]=len(key_ids)
            mesh.materials.append(bpy.data.materials[finish])
        chosen[i]=key_ids[part,finish]
    mesh.polygons.foreach_set("material_index",chosen)
    obj["relay_slot_groups"]=",".join(group for group,_ in key_ids)
    return cockpit


def build_bvh(parts):
    points=[]
    polygons=[]
    for obj in parts:
        name=obj.name.lower()
        if "seat" in name or "dash" in name or "interior" in name or "salon" in name:
            continue
        mesh=obj.data
        mesh.calc_loop_triangles()
        at=len(points)
        points.extend(v.co.copy() for v in mesh.vertices)
        polygons.extend(tuple(at+i for i in t.vertices) for t in mesh.loop_triangles)
    return BVHTree.FromPolygons(points,polygons,all_triangles=True)


def thin_light(builder,bvh,part,material,x,z,w,h,front,length,depth=.009,lean=0.):
    origin_y=-length*.62 if front else length*.62
    direction=Vector((0.,1. if front else -1.,0.))
    station,normal,_,_=bvh.ray_cast(Vector((x,origin_y,z)),direction)
    if station is None:
        for reduction in (.95,.90,.84):
            station,normal,_,_=bvh.ray_cast(Vector((x*reduction,origin_y,z)),direction)
            if station is not None:
                x*=reduction
                break
    if station is None:
        return None
    fallback=station.y
    slope_x=-normal.x/normal.y if abs(normal.y)>.28 else .0
    slope_z=-normal.z/normal.y if abs(normal.y)>.28 else .0
    slope_x=max(-.75,min(.75,slope_x))
    slope_z=max(-.65,min(.65,slope_z))
    coords=[]
    for i in range(20):
        fx=cos(tau*i/20.)
        fz=sin(tau*i/20.)
        u=x+fx*w*.5
        v=z+h*.5*fz+lean*fx*w
        point,_,_,_=bvh.ray_cast(Vector((u,origin_y,v)),direction)
        tangent=fallback+(u-x)*slope_x+(v-z)*slope_z
        y=tangent if point is None else max(tangent-.032,min(tangent+.032,point.y))
        coords.append((u,y+(-depth if front else depth),v))
    midpoint=(x,fallback+(-depth if front else depth),z)
    for a,b in zip(coords,coords[1:]+coords[:1]):
        builder.face(part,material,(midpoint,a,b) if front else (midpoint,b,a))
    return midpoint


def fit_lamps(config,parts):
    length,width,height=config.size
    bvh=build_bvh(parts)
    kit=Components()
    # Each design gets its own fascia placement and emitter shape.
    form={
        "quarry-rs":(.352,.531,.382,.52,.161),
        "ironwood-57":(.376,.442,.363,.43,.142),
        "meridian-r6":(.321,.442,.359,.47,.165),
        "velora-gt":(.385,.557,.306,.551,.175),
        "cipher-gt":(.365,.486,.356,.579,.179),
        "argent-x10":(.401,.438,.364,.596,.164),
        "vesper-r":(.387,.493,.385,.555,.178),
        "caldera-r":(.387,.499,.349,.613,.177),
        "lumen-s4":(.372,.463,.288,.667,.181),
        "camaro-v8":(.327,.428,.297,.529,.172),
        "solstice-gt":(.358,.496,.333,.681,.162),
        "solstice-r":(.358,.496,.333,.681,.162),
        "aster-gts":(.354,.454,.354,.609,.147),
    }
    fx,fz,rx,rz,wide=form[config.id]
    for s,side in ((-1,"neg"),(1,"pos")):
        for front,x,z in ((True,fx*width,fz*height),(False,rx*width,rz*height)):
            label="headlamp" if front else "taillamp"
            size=wide*width
            x*=s
            shape=label+"_"+side
            low=.039 if front else .035
            if config.id=="ironwood-57" and front:
                size=.128
                low=.086
            if config.id!="aster-gts":
                thin_light(kit,bvh,shape,"Coated trim",x,z,size*1.07,low*1.45,front,length,.006,
                           .035*s if config.id!="ironwood-57" else 0.)
                thin_light(kit,bvh,shape,"Head reflector" if front else "Tail lens",x,z,size*.84,low,front,length,.012,
                           .035*s if config.id!="ironwood-57" else 0.)
                if front:
                    thin_light(kit,bvh,shape,"Daytime ring",x,z-.023,size*.87,.009,front,length,.015,.035*s)
                else:
                    thin_light(kit,bvh,shape,"Reverse lens",x-s*size*.132,z-.026,size*.24,.016,front,length,.014)
            center=s*min(width*.425,abs(x)+size*.28)
            dest=("signal_front_" if front else "signal_rear_")+side
            thin_light(kit,bvh,dest,"Indicator lens",center,z+(.028 if front else -.041),size*.31,.018,
                       front,length,.017,.05*s)
    # A true intake finder at the centre of the nose supplies the existing fitment routine.
    intake_width=.432
    for i in range(0 if config.id=="aster-gts" else 6):
        z=height*.223+i*.0145
        thin_light(kit,bvh,"bumper_front","Grille inlet",0.,z,width*intake_width-i*.014,.010,
                   True,length,.016)
    kit.finish(composite_collection("Optics, indicators and front intake"))
    if config.id=="solstice-r":
        # Position the wing feet on the rear deck itself, in chassis coordinates.
        aero=Components()
        def panel(x,y,z,w,d,h):
            corners=[(x+u*w*.5,y+v*d*.5,z+t*h*.5+v*d*.05) for t in (-1,1) for v in (-1,1) for u in (-1,1)]
            for indices in ((0,1,3,2),(4,6,7,5),(0,4,5,1),(2,3,7,6),(0,2,6,4),(1,5,7,3)):
                aero.face("wing","Carbon weave",[corners[i] for i in indices])
        y=length*.406
        top=height*.942
        panel(0,y,top,width*.885,.222,.036)
        for sign in (-1,1):
            x=sign*width*.235
            hit,*_=bvh.ray_cast(Vector((x,y,height*2)),Vector((0,0,-1)))
            base=hit.z-.022 if hit else .76
            panel(x,y,(base+top)*.5,.036,.103,top-base)
            panel(sign*width*.443,y,top,.017,.25,.109)
        aero.finish(composite_collection("Circuit package"))
    if config.id in ("quarry-rs","lumen-s4","camaro-v8"):
        fit_quarry_trim(config,bvh)


def fit_quarry_trim(config,bvh):
    # The low-poly source has a continuous door plane and no exterior mirrors.
    # Place the extra pieces against the evaluated body without reshaping the source shell.
    length,width,height=config.size
    kit=Components()
    for sign,side in ((-1,"neg"),(1,"pos")):
        direction=Vector((-sign,0,0))
        def surface(station,z):
            point,_,_,_=bvh.ray_cast(Vector((sign*width,station,z)),direction)
            return point.x if point else sign*width*.47
        y=-length*.087
        z=height*.64
        x=surface(y,z)
        station=(x+sign*.063,y+.04,z+.039)
        body=(
            (x-sign*.018,y-.03,z-.061),
            (x+sign*.14,y+.026,z-.008),
            (x+sign*.23,y+.103,z+.023),
            (x+sign*.20,y+.174,z+.030),
            (x+sign*.095,y+.156,z+.075),
            (x+sign*.020,y+.088,z+.069),
        )
        for first,second in zip(body,body[1:]+body[:1]):
            kit.face("mirror_"+side,"Coated trim",(first,second,station))
        kit.face("mirror_"+side,"Mirror",body[2:5])
        door_y=length*.076
        door_z=height*.546
        x=surface(door_y,door_z)+sign*.008
        kit.face("body","Coated trim",((x,door_y-.067,door_z-.008),(x,door_y+.062,door_z-.008),
                                     (x,door_y+.047,door_z+.013),(x,door_y-.063,door_z+.013)))
        for j in range(9):
            start=-length*.21+j*length*.045
            end=start+length*.046
            zs=height*.21
            xs=surface(start,zs)+sign*.004
            xe=surface(end,zs)+sign*.004
            kit.face("skirt_"+side,"Coated trim",((xs,start,zs-.017),(xe,end,zs-.017),
                (xe,end,zs+.016),(xs,start,zs+.016)))
    kit.finish(composite_collection("Quarry door handles, rocker trim and mirrors"))


def decimate(obj,ratio):
    if ratio>=.998:
        return
    bpy.ops.object.select_all(action="DESELECT")
    obj.select_set(True)
    bpy.context.view_layer.objects.active=obj
    op=obj.modifiers.new("Runtime mesh budget","DECIMATE")
    op.ratio=ratio
    op.use_collapse_triangulate=True
    bpy.ops.object.modifier_apply(modifier=op.name)


def remove_source_badges(parts):
    for obj in parts:
        slots={i for i,material in enumerate(obj.data.materials) if material and material.name.startswith("logo.")}
        if not slots:
            continue
        edit=bmesh.new()
        edit.from_mesh(obj.data)
        bmesh.ops.delete(edit,geom=[face for face in edit.faces if face.material_index in slots],context="FACES")
        edit.to_mesh(obj.data)
        edit.free()
        obj.data.update()


def prepare(config):
    parts,stations=normalized_objects(config)
    if config.id=="cipher-gt":
        cut_embedded_wheels(parts[0],config,stations)
    if config.id=="aster-gts":
        remove_source_badges(parts)
    make_finishes({
        "Paint":(config.color,.237,config.metal),
        "Pearl stripe":((.72,.74,.72),.31,.27),
        "Carbon weave":((.028,.037,.044),.323,.31),
        "Wheel lips":((.48,.526,.566),.21,.83),
        "Wheel barrels":((.077,.084,.093),.39,.51),
        "Indicator lens":((.52,.194,.019),.31,.13),
        "Grille inlet":((.014,.018,.022),.67,.20),
        "Caliper":((config.color[0]*.65+.08,config.color[1]*.68+.03,config.color[2]*.75+.012),.34,.32)
    })
    trim_normals()
    raw=np.array([len(obj.data.polygons) for obj in parts],dtype=np.float64)
    budget=48000 if config.id=="caldera-r" else 42000
    weights=np.sqrt(raw)
    allocations=budget*weights/weights.sum()
    cockpit=defaultdict(list)
    for obj,target in zip(parts,allocations):
        result=classify(config,obj,stations)
        for group,coords in result.items():
            cockpit[group].extend(coords)
        count=len(obj.data.polygons)
        if config.id=="aster-gts" and obj.name in ASTER_PAINT_PANELS:
            # Keep the additional curvature on the large close-up panels.
            target=max(target,10500 if obj.name==config.anchor else 3200)
        ratio=min(1.,max(240.,target)/max(1,count))
        if config.id=="quarry-rs":
            edge=obj.modifiers.new("Factory panel edge","BEVEL")
            edge.width=.007
            edge.segments=2
            edge.limit_method="ANGLE"
            edge.angle_limit=.62
        decimate(obj,ratio)
        obj["relay_lods"]=[1.,.51,.205]
        if count>25:
            # Preserve edge creases while keeping the studio normals coherent.
            for face in obj.data.polygons:
                face.use_smooth=True
    fit_lamps(config,parts)
    scene=bpy.context.scene
    radius=config.tires
    hubs=[((-1 if i%2==0 else 1)*config.tracks[i//2]*.5,stations[i//2],
           radius[i//2],config.tread[i//2]) for i in range(4)]
    wheels(config,hubs)
    windows=cockpit["windshield"]
    rear=cockpit["window_rear"]
    length,width,height=config.size
    front=float(np.quantile([-v[1] for v in windows],.75)) if windows else length*.19
    rear=float(np.quantile([-v[1] for v in rear],.26)) if rear else -length*.21
    if config.id=="aster-gts":
        # Use the cowl and rear seat bulkhead, rather than side and roof
        # faces that share the source's glazing material.
        front,rear=.78,-1.52
    elif front-rear<1.42:
        front,rear=max(front,length*.18),min(rear,-length*.19)
    if config.cabin!="authored" or config.id=="meridian-r6":
        add_cockpit(config,(front,rear),augment=config.cabin=="authored")
    else:
        steering=next((o for o in parts if o.name.lower().startswith("steering")),None)
        if steering:
            point=np.mean(read(steering.data.vertices,"co",3),axis=0)
            scene["relay_pivot_steering"]=tuple(map(float,point[[0,2,1]]*(1.,1.,-1.)))
    scene.name=config.label
    scene["model"]=config.label
    scene["relay_ride"]=config.ride
    if not any(poly.material_index==0 for obj in parts for poly in obj.data.polygons):
        raise ValueError(f"{config.id} imported an empty material assignment")
    return dict(model=config.id,length=length,width=width,height=height,wheelbase=config.axle,
                front_overhang=stations[-1],track=config.tracks,radii=config.tires,tread=config.tread,ride=config.ride)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source",type=Path)
    parser.add_argument("output",type=Path)
    parser.add_argument("--authoring",type=Path)
    args=parser.parse_args(sys.argv[sys.argv.index("--")+1:])
    config=source_for(args.source.name)
    bpy.ops.wm.open_mainfile(filepath=str(args.source),load_ui=False,use_scripts=False)
    args.output.mkdir(parents=True,exist_ok=True)
    report=prepare(config)
    if args.authoring:
        args.authoring.mkdir(parents=True,exist_ok=True)
        save_model(config.label,config.ride,args.authoring/f"{config.id}.blend")
    export(args.output/f"{config.id}.glb")
    (args.output/f"{config.id}.json").write_text(json.dumps(report,indent=2)+"\n",encoding="utf-8")


if __name__=="__main__":
    main()
