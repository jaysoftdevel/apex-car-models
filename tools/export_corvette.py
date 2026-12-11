"""Export the fitted C7 Stingray to Apex Relay's three-LOD vehicle format."""

from collections import defaultdict
from pathlib import Path
import sys

import bpy
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parent))
from export_gtr import BATCH_TRIANGLES, atlas, extract, source_positions
from export_mustang import Glb, png
from export_nsx import append_batch
from prepare_corvette import INTERIOR, PIVOTS, RIDE


BODY_LODS = (.243,.080,.027)
DETAIL_LODS = (.062,.020,.008)
LAMP_LODS = (.204,.059,.022)
TIRE_LODS = (.055,.016,.006)
RIM_LODS = (.058,.018,.006)
SMALL_WHEEL_LODS = (.076,.026,.010)
WIDTH = (.245,.285)
RADIUS = (.32705,.33950)
DISC_RADIUS = (.1725,.169)
CORNERS = ("FR","FL","RR","RL")
MATERIALS = {
    "Paint":((1.,1.,1.),.244,.53),
    "Coated trim":((.029,.035,.040),.271,.53),
    "Graphite grille":((.028,.031,.036),.56,.31),
    "Rubber seal":((.022,.025,.028),.684,.10),
    "Undertray":((.019,.022,.026),.68,.13),
    "Window":((.29,.37,.45),.098,0.),
    "Window border":((.020,.024,.030),.28,.27),
    "Chrome":((.69,.75,.80),.163,.91),
    "Brushed alloy":((.42,.45,.48),.316,.79),
    "Gunmetal":((.073,.081,.092),.335,.61),
    "Mirror":((.67,.73,.80),.09,.92),
    "Flag emblem":((1.,1.,1.),1.,1.),
    "Head lens":((.78,.85,.92),.094,0.),
    "Fluted lens":((.66,.72,.81),.14,0.),
    "Head reflector":((.73,.79,.85),.19,.47),
    "Daytime ring":((.74,.81,.89),.19,.11),
    "Tail glass":((.48,.016,.010),.15,0.),
    "Fluted tail glass":((.53,.022,.012),.17,0.),
    "Tail lens":((.63,.024,.012),.212,.12),
    "Stop lens":((.60,.013,.008),.208,.10),
    "Reverse lens":((.63,.68,.74),.23,.20),
    "Red reflector":((.39,.018,.012),.27,.13),
    "Amber reflector":((.58,.198,.018),.28,.13),
    "Plate dark":((.058,.061,.068),.46,.06),
    "Plate white":((.74,.74,.71),.42,.05),
    "Plate green":((.08,.32,.075),.49,.07),
    "Plate blue":((.055,.23,.47),.46,.07),
    "Tire":((.84,.85,.86),.83,.025),
    "Wheel spokes":((.073,.084,.093),.31,.72),
    "Brake steel":((.42,.44,.47),.34,.83),
    "Caliper":((.43,.017,.024),.34,.38),
    **INTERIOR,
}
SOURCE = {
    "Brushed steel":"Brake steel", "Callipers":"Caliper", "Car Paint_Black":"Coated trim",
    "Car Paint_Main":"Paint", "Chrome":"Chrome", "Chrome_Dark":"Gunmetal",
    "Corvette_Logo":"Flag emblem", "Glass_Clear":"Head lens", "Glass_Clear_Ridged":"Fluted lens",
    "Glass_Clear_Ridged_Unwraped":"Fluted lens", "Glass_Headlight":"Head lens",
    "Glass_Orange":"Amber reflector", "Glass_Orange_Bump":"Amber reflector",
    "Glass_Red":"Tail glass", "Glass_Red_Blured":"Tail glass", "Glass_Red_Bump":"Red reflector",
    "Glass_Red_Ridged_Unwraped":"Fluted tail glass", "Glass_Tinted":"Window", "Glass_Windshield":"Window",
    "Infinite_Black":"Undertray", "Light":"Head reflector", "Light_Rear":"Tail lens",
    "Light_Rear_Red":"Stop lens", "Metal_rough":"Brushed alloy", "Metal_Rough_Black":"Gunmetal",
    "NumberBlue":"Plate blue", "NumberDark":"Plate dark", "NumberGreen":"Plate green", "NumberWhite":"Plate white",
    "Plastic_Black":"Graphite grille", "Rim Paint":"Wheel spokes", "Rubber_Black":"Rubber seal",
    "Tire_rubber":"Tire", "Window_Border":"Window border", **{name:name for name in INTERIOR},
}
ATTACHMENTS = {
    "Hood":"hood_trim", "Hood.001":"hood_trim", "Hood.002":"hood_trim", "Hood.003":"hood_trim",
    "Plane.001":"hood_trim", "Front_Logo":"bumper_front", "Front Bumper":"bumper_front",
    "Front Bumper.001":"bumper_front", "Grill_Rim":"bumper_front", "Grill":"bumper_front",
    "Chrome_Part_Grill":"bumper_front", "Grill.001":"bumper_front", "Guide_Grill.001":"bumper_front",
    "Guide_Grill.002":"bumper_front", "F_Grill":"bumper_front",
    "Rear Bumper":"bumper_rear", "Rear Bumper.002":"bumper_rear", "Rear Bumper.005":"bumper_rear",
    "Rear Bumper.006":"bumper_rear", "Grill#3":"bumper_rear", "Grill#4":"bumper_rear",
    "Rear_AirVents":"bumper_rear", "Vert":"bumper_rear", "Rear#1":"bumper_rear", "Rear#2":"bumper_rear",
    "NumberR":"bumper_rear", "Muflers":"bumper_rear", "Trunk Area":"rear_deck", "Rear_Logo":"rear_deck",
    "Corvette":"rear_deck", "Rear Windshield":"window_rear", "Rear Windshield_BB":"window_rear",
    "Windshield":"windshield", "Windshield_BB":"windshield",
}
BILATERAL = {
    "Window.001":"window_side", "Rear Wiindow":"window_side", "Rear Wiindow_BB":"window_side",
    "SV_Mirorrs":"mirror", "SV_Mirorr":"mirror", "Panel under Door.001":"skirt",
    "Panel under Door":"skirt",
}


def materials(glb):
    glb.document["extensionsUsed"] = ["KHR_materials_clearcoat","KHR_materials_ior","KHR_materials_transmission"]
    rubber = atlas(glb,"Corvette rubber color")
    rubber_normal = atlas(glb,"Corvette rubber normal")
    enamel = atlas(glb,"Corvette flag colors")
    badge_mr = atlas(glb,"Corvette flag metal and roughness")
    t = np.arange(256,dtype=np.float32)/256.
    u,v = np.meshgrid(t,t)
    ridge = np.sin(2.*np.pi*16.*u)*.18
    axis_x = -ridge + np.cos(2.*np.pi*32.*v)*.014
    normals = np.stack((axis_x,np.zeros_like(axis_x),np.sqrt(1.-axis_x*axis_x)),axis=-1)
    flutes = glb.texture(png(np.uint8(np.round((normals*.5+.5)*255))),"image/png","Lamp microfluting")
    coats = {"Paint":(.97,.123),"Coated trim":(.73,.215),"Wheel spokes":(.70,.205)}
    transmission = {"Window":.89,"Head lens":.88,"Fluted lens":.74,"Tail glass":.77,"Fluted tail glass":.72}
    indices = {}
    for name,(color,roughness,metallic) in MATERIALS.items():
        pbr = {"baseColorFactor":[*color,1.],"roughnessFactor":roughness,"metallicFactor":metallic}
        material = {"name":name,"pbrMetallicRoughness":pbr}
        if name=="Tire":
            pbr["baseColorTexture"] = rubber
            material["normalTexture"] = {**rubber_normal,"scale":.57}
        if name=="Flag emblem":
            pbr["baseColorTexture"] = enamel
            pbr["metallicRoughnessTexture"] = badge_mr
        if name.startswith("Fluted"):
            material["normalTexture"] = {**flutes,"scale":.54}
        if name in coats:
            coat,rough = coats[name]
            material["extensions"] = {"KHR_materials_clearcoat":{"clearcoatFactor":coat,"clearcoatRoughnessFactor":rough}}
        if name in transmission:
            material["doubleSided"] = True
            material["extensions"] = {
                "KHR_materials_transmission":{"transmissionFactor":transmission[name]},"KHR_materials_ior":{"ior":1.51}}
        if name in {"Cluster markings","Cluster needles"}:
            material["emissiveFactor"] = [c*.72 for c in color]
        indices[name] = len(glb.document["materials"])
        glb.document["materials"].append(material)
    return indices


def body_coords(points):
    x,y,z = points.T
    return np.column_stack((x,z-RIDE,-y)), np.ones_like(points)


def wheel_coords(points,center,scale):
    return ((points-center)[:,[0,2,1]]*scale*(1.,1.,-1.),np.broadcast_to(scale,points.shape))


def routing(obj, layer, source, corner):
    name = obj.name
    material = SOURCE[source]
    if corner is not None:
        return ("brake" if name.startswith("Calipers") else "wheel")+str(corner), material
    if name.startswith("SV_Mirorr") and source=="Chrome":
        material = "Mirror"
    if name.endswith("_BB"):
        material = "Window border"
    if name=="Rear#2":
        material = "Red reflector"
    if layer=="Front_Headlights":
        if source=="Light" and name.startswith("Headlights_Housing"):
            material = "Daytime ring"
        return "headlamp",material
    if layer=="Rear_Light":
        return "taillamp",material
    if layer=="Tail_Lights":
        return "rear_deck",material
    return obj.get("runtime_group",BILATERAL.get(name,ATTACHMENTS.get(name,"body"))),material


def export(path):
    wheels = bpy.data.collections["Wheels"]
    chassis = [obj for obj in bpy.context.scene.objects if obj.type=="MESH" and obj.name not in wheels.objects]
    parents = {obj.name[-2:]:obj for obj in wheels.objects if obj.type=="EMPTY"}
    rig = []
    for index,suffix in enumerate(CORNERS):
        wheel_objects = list(parents[suffix].children)
        tire = next(obj for obj in wheel_objects if obj.name.startswith("Tires"))
        caliper = bpy.data.objects["Calipers_"+suffix]
        points = source_positions(tire,tire.data)
        lo,hi = points.min(0),points.max(0)
        width,length,height = hi-lo
        axle = index//2
        scale = np.array([WIDTH[axle]/width,2*RADIUS[axle]/height,2*RADIUS[axle]/length])
        center = (lo+hi)*.5
        rotor = next(obj for obj in wheel_objects if obj.name.startswith("Brake_rotor"))
        rotor_points = source_positions(rotor,rotor.data)-center
        rotor_radius = np.linalg.norm(rotor_points[:,[2,1]]*scale[1:],axis=1).max()
        brake_factor = DISC_RADIUS[axle]/rotor_radius
        brake_scale = scale * (1.,brake_factor,brake_factor)
        rig.append(([*wheel_objects,caliper],center,scale,brake_scale))

    glb = Glb()
    ids = materials(glb)
    for lod in range(3):
        data = defaultdict(list)

        def collect(obj,ratio,transform,corner=None):
            layer = obj.users_collection[0].name
            keys = {i:routing(obj,layer,m.name,corner) for i,m in enumerate(obj.data.materials)}
            for (group,material), arrays in extract(obj,ratio,transform,keys.__getitem__).items():
                for array in arrays:
                    split = group in {"headlamp","taillamp","window_side","mirror","skirt"}
                    if not split:
                        data[group,material].append(array)
                        continue
                    triangles = array.reshape(-1,3,8)
                    x = triangles[:,:,0].mean(axis=1)
                    if obj.name=="Rear_Lights":
                        reverse = abs(x)<.515
                        options = (("Reverse lens",reverse),(material,~reverse))
                    else:
                        options = ((material,np.ones(len(x),dtype=bool)),)
                    for finish,mask in options:
                        for side,sign in (("neg",x<0),("pos",x>=0)):
                            selected = sign&mask
                            if selected.any():
                                data[group+"_"+side,finish].append(triangles[selected].reshape(-1,8))

        for obj in sorted(chassis,key=lambda obj:obj.name):
            name = obj.users_collection[0].name
            if name in {"Interior","Driving instruments"}:
                ratio = (1.,.53,.23)[lod]
            elif name=="Body":
                ratio = BODY_LODS[lod]
            elif name in {"Front_Headlights","Side_Reflecotrs","Rear_Light","Tail_Lights"}:
                ratio = LAMP_LODS[lod]
            else:
                ratio = DETAIL_LODS[lod]
            if name not in {"Interior","Driving instruments"} and len(obj.data.polygons)<750:
                ratio = max(ratio,(1.,.72,.37)[lod])
            collect(obj,ratio,body_coords)
        for corner,(parts,center,scale,brake_scale) in enumerate(rig):
            for obj in sorted(parts,key=lambda obj:obj.name):
                if obj.name.startswith("Tires"):
                    ratio = TIRE_LODS[lod]
                elif obj.name.startswith("The_Rim"):
                    ratio = RIM_LODS[lod]
                else:
                    ratio = SMALL_WHEEL_LODS[lod]
                if len(obj.data.polygons)<550 or obj.name.startswith("Logo") and obj.data.materials[0].name=="Corvette_Logo":
                    ratio = max(ratio,(.45,.21,.08)[lod])
                dimensions = brake_scale if obj.name.startswith(("Brake_rotor","Calipers")) else scale
                collect(obj,ratio,lambda points:wheel_coords(points,center,dimensions),corner)

        grouped = defaultdict(list)
        count = 0
        for (group,material), arrays in sorted(data.items()):
            vertices = np.concatenate(arrays)
            if group in PIVOTS:
                vertices[:,:3] -= PIVOTS[group]
            for start in range(0,len(vertices),3*BATCH_TRIANGLES):
                grouped[group].append(append_batch(glb,vertices[start:start+3*BATCH_TRIANGLES],ids[material]))
            count += len(vertices)//3
        for group,primitives in grouped.items():
            glb.mesh(f"LOD{lod}/{group}",primitives,PIVOTS.get(group))
        print(f"Corvette C7 LOD{lod}: {count:,} triangles in {len(grouped)} groups",flush=True)
    glb.save(path)
    print(f"Saved {path.name} ({path.stat().st_size/2**20:.1f} MiB)")


if __name__=="__main__":
    export(Path(sys.argv[sys.argv.index("--")+1]).resolve())
