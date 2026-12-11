"""Export the fitted Audi TT RS to the three-LOD Apex Relay vehicle format."""

from collections import defaultdict
from pathlib import Path
import sys

import bpy
import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components

sys.path.insert(0, str(Path(__file__).resolve().parent))
from export_gtr import BATCH_TRIANGLES, atlas, extract, read, source_positions
from export_mustang import Glb
from export_nsx import append_batch
from prepare_audi import CABIN_MATERIALS, PIVOTS, RIDE


BODY_LODS = (.28, .083, .024)
RUNNING_LODS = (.108, .034, .010)
CABIN_LODS = (.76, .24, .061)
CORNERS = ("Front Right", "Front Left", "Back Right", "Back Left")
TIRE_WIDTH = .255
TIRE_RADIUS = .3305

MATERIALS = {
    "Paint": ((1.,1.,1.), .245, .51),
    "Gloss trim": ((.037,.041,.046), .29, .55),
    "Graphite grille": ((.026,.028,.032), .44, .44),
    "Satin exterior": ((.072,.081,.090), .38, .64),
    "Matte rubber": ((.025,.028,.031), .60, .12),
    "Window": ((.30,.38,.43), .093, .0),
    "Head lens": ((.78,.85,.93), .11, .0),
    "Tail glass": ((.43,.018,.014), .14, .0),
    "Head reflector": ((.71,.76,.83), .20, .45),
    "Daytime ring": ((.73,.79,.86), .24, .10),
    "Tail lens": ((.56,.017,.010), .22, .09),
    "Stop lens": ((.59,.015,.008), .19, .12),
    "Reverse lens": ((.60,.67,.73), .23, .20),
    "Red reflector": ((.33,.012,.008), .29, .43),
    "Lamp housing": ((.052,.057,.063), .45, .46),
    "Chrome": ((.71,.75,.80), .19, .92),
    "Mirror": ((.62,.68,.74), .09, .92),
    "Red emblem": ((.64,.015,.010), .29, .26),
    "Plate": ((.57,.58,.60), .42, .04),
    "Tire": ((.80,.81,.82), .83, .02),
    "Wheel spokes": ((.51,.55,.60), .29, .71),
    "Wheel barrels": ((.073,.081,.093), .31, .75),
    "Brake steel": ((.41,.43,.45), .36, .86),
    "Brake hub": ((.177,.194,.218), .47, .74),
    "Caliper": ((.109,.031,.026), .32, .53),
    **CABIN_MATERIALS,
}

SOURCE = {
    "Car Paint":"Paint", "Black Metal":"Gloss trim", "Headlights Bkgr":"Lamp housing",
    "Matte Black":"Matte rubber", "Matte Glass":"Satin exterior", "Black TInt Glass":"Window",
    "Glossy black":"Gloss trim", "Glossy Black":"Gloss trim", "Light Black Metal":"Satin exterior",
    "Glossy Less Mirr":"Chrome", "Glossy":"Chrome", "Grey Glossy":"Satin exterior",
    "Mirror":"Mirror", "Red":"Red emblem", "White Plastic":"Plate", "Tires":"Tire",
    "Silver":"Wheel spokes", "Brake Disck":"Brake steel", "Metal Grey":"Brake hub",
    "Headlights Light":"Daytime ring", "Glass":"Head lens", "Lower Light":"Head reflector",
    "Red Metal":"Red reflector", "Red Light":"Tail lens", "Lower Light Red":"Stop lens",
}


def materials(glb):
    glb.document["extensionsUsed"] = ["KHR_materials_clearcoat", "KHR_materials_ior",
                                     "KHR_materials_transmission"]
    rubber = atlas(glb, "Audi rubber color")
    rubber_normal = atlas(glb, "Audi rubber normal")
    transmission = {"Window":.91,"Head lens":.88,"Tail glass":.77}
    clearcoat = {"Paint":(.97,.126),"Gloss trim":(.73,.24),"Wheel spokes":(.65,.24)}
    indices = {}
    for name, (color, roughness, metallic) in MATERIALS.items():
        pbr = {"baseColorFactor":[*color,1.], "roughnessFactor":roughness, "metallicFactor":metallic}
        material = {"name":name, "pbrMetallicRoughness":pbr}
        if name == "Tire":
            pbr["baseColorTexture"] = rubber
            material["normalTexture"] = {**rubber_normal, "scale":.58}
        if name in clearcoat:
            coat, roughness = clearcoat[name]
            material["extensions"] = {"KHR_materials_clearcoat": {
                "clearcoatFactor":coat, "clearcoatRoughnessFactor":roughness}}
        if name in transmission:
            material["extensions"] = {
                "KHR_materials_transmission": {"transmissionFactor": transmission[name]},
                "KHR_materials_ior": {"ior":1.51},
            }
            material["doubleSided"] = True
        if name in {"Gauge ticks","Gauge needles"}:
            material["emissiveFactor"] = [c*.72 for c in color]
        indices[name] = len(glb.document["materials"])
        glb.document["materials"].append(material)
    return indices


def body_coordinates(points):
    x, y, z = points.T
    return np.column_stack((x, z-RIDE, -y)), np.ones_like(points)


def wheel_coordinates(points, center, sizes):
    return ((points-center)[:,[0,2,1]]*sizes*(1.,1.,-1.), np.broadcast_to(sizes, points.shape))


def panel_limits(points):
    lo, hi = points.min(axis=0), points.max(axis=0)
    if lo[1] > 1.53 and lo[2] > .89:
        return "wing"
    if lo[1] < -1.90 and hi[1] < -.60 and lo[2] > .62 and hi[0]-lo[0] > 1.4:
        return "hood_trim"
    if hi[1] < -1.42 and hi[2] < .68:
        return "bumper_front"
    if lo[1] > 1.38 and hi[2] < .83:
        return "bumper_rear"
    return "body"


def tag_body(obj):
    # The author joined the shell islands into one object. Keep the seams and
    # crash parts by assigning temporary material slots before decimation.
    mesh = obj.data
    world = source_positions(obj, mesh)
    edges = read(mesh.edges, "vertices", 2, np.int32)
    count, islands = connected_components(coo_matrix((np.ones(len(edges),np.int8), edges.T),
                          shape=(len(world),len(world))).tocsr(), directed=False)
    ordered = np.argsort(islands, kind="stable")
    starts = np.r_[0,np.flatnonzero(np.diff(islands[ordered]))+1,len(islands)]
    groups = [panel_limits(world[ordered[starts[i]:starts[i+1]]]) for i in range(count)]
    indices = read(mesh.loops, "vertex_index", 1, np.int32).ravel()
    polys = read(mesh.polygons, "loop_start", 1, np.int32).ravel()
    authored = read(mesh.polygons, "material_index", 1, np.int32).ravel()
    pairs, inverse = np.unique(np.column_stack((islands[indices[polys]], authored)), axis=0, return_inverse=True)
    offset = len(mesh.materials)
    keys = []
    remap = []
    for island, slot in pairs:
        source = mesh.materials[slot].name
        key = ("rear_deck", "Stop lens") if source == "Matte Glass" else (groups[island],SOURCE[source])
        if key not in keys:
            keys.append(key)
            mesh.materials.append(bpy.data.materials.new(f"Apex {key[0]} {key[1]}"))
        remap.append(keys.index(key))
    mesh.polygons.foreach_set("material_index", np.asarray(remap, dtype=np.int32)[inverse]+offset)
    return {i+offset:key for i,key in enumerate(keys)}


LAMP_OBJECTS = {"Headlights", "Headlights Exterior", "TailLights", "TailLights Interior"}
PAIR_GROUPS = {**{name:("taillamp" if name.startswith("Tail") else "headlamp") for name in LAMP_OBJECTS},
               "Side Windows":"window_side","Mirrors":"mirror","Back Vents":"taillamp"}


def source_key(obj, source, corner):
    material = SOURCE.get(source, source)
    name = obj.name
    if corner is not None:
        if name.startswith("Brake Pad"):
            return f"brake{corner}", "Caliper" if source in {"Black Metal","Glossy black"} else material
        if name.startswith("Rim") and source == "Glossy Black":
            material = "Wheel barrels"
        return f"wheel{corner}", material
    if name.startswith("Tail"):
        material = {"Glass":"Tail glass","Lower Light":"Reverse lens"}.get(source, material)
    group = {"Front Window":"windshield","Back Window":"window_rear","Rear Bumper":"bumper_rear",
             "Grill":"bumper_front","Radiator":"bumper_front","Under Trunk":"bumper_front",
             "License Plate Back":"bumper_rear","License Plate Front":"bumper_front",
             "Audi Logo Back":"rear_deck","Back Camera":"rear_deck"}.get(name,"body")
    if name == "Grill":
        material = "Graphite grille"
    return obj.get("runtime_group", PAIR_GROUPS.get(name,group)), material


def export(path):
    body = bpy.data.objects["Car Body"]
    body_groups = tag_body(body)
    chassis = [obj for obj in bpy.context.scene.objects if obj.type == "MESH" and
               not any(c.name=="Wheels" for c in obj.users_collection)]
    corners = []
    for suffix in CORNERS:
        wheels = [obj for obj in bpy.data.collections["Wheels"].objects if obj.name.rstrip(".").endswith(suffix)]
        assert len(wheels) == 4, suffix
        tire = next(obj for obj in wheels if obj.name.startswith("Tire "))
        coords = source_positions(tire,tire.data)
        lo,hi = coords.min(axis=0),coords.max(axis=0)
        width,length,height = hi-lo
        corners.append((wheels,(lo+hi)*.5,np.array([TIRE_WIDTH/width,2*TIRE_RADIUS/height,2*TIRE_RADIUS/length])))

    glb = Glb()
    ids = materials(glb)
    for lod in range(3):
        data = defaultdict(list)

        def collect(obj, ratio, transform, corner=None):
            if obj == body:
                keys = body_groups
            else:
                keys = {i:source_key(obj,m.name,corner) for i,m in enumerate(obj.data.materials)}
            for (group,material), arrays in extract(obj,ratio,transform,keys.__getitem__).items():
                for array in arrays:
                    if obj.name not in PAIR_GROUPS:
                        data[group,material].append(array)
                        continue
                    triangles = array.reshape(-1,3,8)
                    neg = triangles[:,:,0].mean(axis=1)<0
                    for side, mask in (("neg",neg),("pos",~neg)):
                        if mask.any():
                            data[group+"_"+side,material].append(triangles[mask].reshape(-1,8))

        for obj in sorted(chassis,key=lambda obj: obj.name):
            ratio = BODY_LODS[lod] if len(obj.data.polygons)>2750 else 1.
            if obj.get("runtime_group") in {"cabin","steering"}:
                ratio = CABIN_LODS[lod]
            collect(obj,ratio,body_coordinates)
        for corner,(wheels,center,sizes) in enumerate(corners):
            for obj in sorted(wheels,key=lambda obj: obj.name):
                brake = obj.name.startswith(("Brake Disk","Brake Pad"))
                scale = sizes * (1.,.841,.841) if brake and corner>=2 else sizes
                ratio = RUNNING_LODS[lod] if len(obj.data.polygons)>23000 else BODY_LODS[lod]
                collect(obj,ratio,lambda points:wheel_coordinates(points, center, scale),corner)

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
        print(f"Audi TT RS LOD{lod}: {count:,} triangles in {len(grouped)} groups")
    glb.save(path)
    print(f"Saved {path.name} ({path.stat().st_size/2**20:.1f} MiB)")


if __name__ == "__main__":
    export(Path(sys.argv[sys.argv.index("--") + 1]).resolve())
