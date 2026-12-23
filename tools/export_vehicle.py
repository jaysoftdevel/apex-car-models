"""Export a prepared Apex Relay car at three mesh detail levels.

Parts use Blender custom properties for grouping. Their coordinates are metres
above ground, with the front along negative Blender Y.
"""

from collections import defaultdict
from pathlib import Path
import math
import sys

import bpy
import numpy as np
from mathutils import Matrix

sys.path.insert(0, str(Path(__file__).resolve().parent))
from export_gtr import BATCH_TRIANGLES, extract
from export_mustang import Glb
from export_nsx import append_batch


LOD = {
    "body": (1., .49, .19), "cabin": (.82, .32, .12),
    "wheels": (.85, .32, .12), "lamps": (1., .64, .30),
    "trim": (.93, .41, .17),
}


def image_node(socket, through=None):
    if socket is None or not socket.is_linked:
        return None
    node=socket.links[0].from_node
    if through and node.type == through:
        return image_node(node.inputs.get("Color"))
    return node.image if node.type=="TEX_IMAGE" else None


def materials(glb, source):
    glb.document["extensionsUsed"] = ["KHR_materials_clearcoat","KHR_materials_transmission","KHR_materials_ior"]
    textures = {}
    indices = {}

    def image_index(image):
        if image not in textures:
            if not image.packed_file:
                if image.size[0] == 0:
                    return None
                image.pack()
            if not image.packed_file:
                return None
            raw = image.packed_file.data
            mime = "image/png" if raw.startswith(b"\x89PNG") else "image/jpeg" if raw.startswith(b"\xff\xd8") else None
            if mime is None:
                # Decode a packed TIFF/TGA/EXR before bundling it as GLB.
                from tempfile import TemporaryDirectory
                with TemporaryDirectory() as temp:
                    target = Path(temp)/"texture.png"
                    image.save(filepath=str(target))
                    raw = target.read_bytes()
                if not raw.startswith(b"\x89PNG"):
                    return None
                mime = "image/png"
            textures[image] = glb.texture(raw,mime,image.name)
        return textures[image]

    for mat in sorted(source,key=lambda m:m.name):
        shader=next((node for node in mat.node_tree.nodes if node.type=="BSDF_PRINCIPLED"),None) if mat.node_tree else None
        albedo = tuple(shader.inputs["Base Color"].default_value) if shader else tuple(mat.diffuse_color)
        rough = shader.inputs["Roughness"].default_value if shader else .52
        metallic = shader.inputs["Metallic"].default_value if shader else .08
        alpha = shader.inputs["Alpha"].default_value if shader else albedo[3]
        pbr = {"baseColorFactor":[*albedo[:3],alpha],"roughnessFactor":max(.04,rough),"metallicFactor":metallic}
        out={"name":mat.get("relay_finish",mat.name),"pbrMetallicRoughness":pbr}
        extensions={}
        transmission=mat.get("relay_transmission", shader.inputs["Transmission Weight"].default_value if shader else 0.)
        if transmission>.05:
            pbr["baseColorFactor"][3]=1.
            extensions["KHR_materials_transmission"]={"transmissionFactor":float(transmission)}
            extensions["KHR_materials_ior"]={"ior":float(shader.inputs["IOR"].default_value) if shader else 1.5}
            out["doubleSided"]=True
        if shader:
            color=image_node(shader.inputs.get("Base Color"))
            if color and (texture:=image_index(color)) is not None:
                pbr["baseColorFactor"][:3]=[1.,1.,1.]
                pbr["baseColorTexture"]=texture
            normal=image_node(shader.inputs.get("Normal"),"NORMAL_MAP")
            if normal and (texture:=image_index(normal)) is not None:
                strength=shader.inputs["Normal"].links[0].from_node.inputs.get("Strength")
                out["normalTexture"]={**texture,"scale":float(strength.default_value) if strength else 1.}
            emissive=shader.inputs.get("Emission Color")
            strength=shader.inputs["Emission Strength"].default_value
            if emissive and strength>0.:
                if (emit:=image_node(emissive)) and (texture:=image_index(emit)) is not None:
                    out["emissiveTexture"]=texture
                    out["emissiveFactor"]=[min(1.,strength)]*3
                elif max(emissive.default_value[:3])>0.:
                    out["emissiveFactor"]=[min(1.,float(c)*strength) for c in emissive.default_value[:3]]
            coat = shader.inputs["Coat Weight"].default_value
            if coat>.02:
                extensions["KHR_materials_clearcoat"]={"clearcoatFactor":coat,
                    "clearcoatRoughnessFactor":shader.inputs["Coat Roughness"].default_value}
        if mat.get("relay_alpha_mask"):
            out.update(alphaMode="MASK",alphaCutoff=.44,doubleSided=True)
        if extensions:
            out["extensions"]=extensions
        indices[mat.name]=len(glb.document["materials"])
        glb.document["materials"].append(out)
    return indices


def normalized(points, ride):
    x,y,z=points.T
    return np.column_stack((x,z-ride,-y)),np.ones_like(points)


def sorted_group(group, positions):
    if group == "rear_and_side_glass":
        centers=positions.mean(axis=1)
        rear=centers[:,2]<-.72
        yield "window_rear",rear
        yield "window_side_neg",~rear & (centers[:,0]<0.)
        yield "window_side_pos",~rear & (centers[:,0]>=0.)
        return
    if group not in {"headlamp","taillamp","mirror","skirt","side_glass"}:
        yield group,np.ones(positions.shape[0],dtype=bool)
        return
    prefix = "window_side" if group=="side_glass" else group
    left=positions[:,:,0].mean(axis=1)<0.
    yield prefix+"_neg",left
    yield prefix+"_pos",~left


def apply_tread_uv(triangles, pivot):
    coords=triangles[:,:,:3]-pivot
    transverse,height,station = np.moveaxis(coords,2,0)
    angle=np.arctan2(height,station)/(2.*math.pi)+.5
    seam=np.ptp(angle,axis=1)>.5
    angle+=seam[:,None] & (angle<.5)
    triangles[:,:,6]=6.*angle
    triangles[:,:,7]=transverse*4.2 + np.hypot(height,station)*1.1


def planar_uv(triangles):
    n=np.abs(triangles[:,:,3:6]).mean(axis=1).argmax(axis=1)[:,None]
    x,y,z=np.moveaxis(triangles[:,:,:3],2,0)
    triangles[:,:,6]=np.where(n==0,z,x)*9.
    triangles[:,:,7]=np.where(n==1,z,y)*9.


def export(path):
    scene=bpy.context.scene
    ride=scene["relay_ride"]
    traffic=bool(scene.get("relay_traffic_export"))
    parts=[obj for obj in scene.objects if obj.type=="MESH" and not obj.get("preview_only")]
    for obj in parts:
        if "relay_subdivision_cap" in obj:
            for modifier in obj.modifiers:
                if modifier.type=="SUBSURF":
                    modifier.levels=min(modifier.levels,obj["relay_subdivision_cap"])
    bpy.context.view_layer.update()
    fallback=bpy.data.materials.get("Undertray") or bpy.data.materials.new("Undertray")
    slots={o.name:{i:(s.material or fallback).name for i,s in enumerate(o.material_slots)} or {0:fallback.name} for o in parts}
    names={m for mapping in slots.values() for m in mapping.values()}
    glb=Glb()
    if scene.get("relay_surface_revision") == 1:
        glb.document["asset"].setdefault("extras", {})["apexSurfaceRevision"] = 1
    finishes=[bpy.data.materials[name] for name in names]
    ids=materials(glb,finishes)
    planar_materials={mat.name for mat in finishes if mat.get("relay_planar_uv")}
    planar_materials.update(("Steering rim","Black leather","Seat cloth","Soft dash"))
    pivots={}
    for key in scene.keys():
        if key.startswith("relay_pivot_"):
            x,y,z=scene[key]
            pivots[key.removeprefix("relay_pivot_")]=np.float32((x,y-ride,z))
    for lod in range(3):
        data=defaultdict(list)
        for obj in sorted(parts,key=lambda o:o.name):
            group=obj.get("relay_group","body")
            if lod==2 and (group.startswith(("speed_","tachometer","speedometer")) or obj.get("relay_near_only")):
                continue
            if lod>0 and obj.get("relay_close_only"):
                continue
            if group.startswith(("wheel","brake")):
                kind="wheels"
            elif group in {"headlamp","taillamp","headlamp_neg","headlamp_pos","taillamp_neg","taillamp_pos"}:
                kind="lamps"
            elif group in {"body","hood_trim","rear_deck","bumper_front","bumper_rear","wing"}:
                kind="body"
            elif group.startswith(("cabin","steering","tachometer","speedometer","speed_")):
                kind="cabin"
            else:
                kind="trim"
            ratio=obj.get("relay_lods",LOD[kind])[lod]
            if len(obj.data.polygons)>90000:
                ratio*=.61
            if len(obj.data.polygons)<1300:
                ratio=max(ratio,(1.,.51,.27)[lod])
            if group.startswith(("speed_","speedometer","tachometer")):
                ratio=1.
            elif traffic and (len(obj.data.polygons)>3 or obj.modifiers):
                # Traffic bodies share the close, mid and distant fitments,
                # with lighter meshes for queues of cars on the same road.
                ratio*= (.79,.67,.53)[lod]
            # A template starts with the game's reduced close mesh. Do not
            # decimate it again on every edit, or decimate tiny trim pieces.
            if (lod == 0 and scene.get("relay_runtime_template")) or (
                    len(obj.data.polygons) <= 3 and not obj.modifiers):
                ratio = 1.
            slot_groups=obj["relay_slot_groups"].split(",") if "relay_slot_groups" in obj else ()
            key=lambda index:(slot_groups[index] if index<len(slot_groups) else group,
                               slots[obj.name].get(index,fallback.name))
            inverse=obj.matrix_world.to_3x3().determinant()<0.
            for (part,mat),arrays in extract(obj,ratio,lambda p:normalized(p,ride),key).items():
                for array in arrays:
                    triangles=array.reshape(-1,3,8)
                    if inverse:
                        triangles=triangles[:,[0,2,1]]
                    if mat=="Tire" and part in pivots:
                        apply_tread_uv(triangles,pivots[part])
                    elif mat in planar_materials:
                        planar_uv(triangles)
                    for target,mask in sorted_group(part,triangles[:,:,:3]):
                        if mask.any():
                            data[target,mat].append(triangles[mask].reshape(-1,8))
        meshes=defaultdict(list)
        count=0
        for (group,mat),arrays in sorted(data.items()):
            v=np.concatenate(arrays)
            tri=v.reshape(-1,3,8)
            cross=np.cross(tri[:,1,:3]-tri[:,0,:3],tri[:,2,:3]-tri[:,0,:3])
            if scene.get("model")=="Nissan Skyline GT-R R34" and mat=="Tire" and group in pivots:
                # Repair the source tire's inward-facing shell before packing it.
                radial=tri[:,:,1:3]-pivots[group][1:3]
                outer=np.linalg.norm(radial,axis=2).max()*.95
                facing=radial.mean(axis=1)
                tread=np.linalg.norm(facing,axis=1)>outer
                if np.einsum("ij,ij->",cross[tread,1:3],facing[tread])<0.:
                    tri[:,[1,2]]=tri[:,[2,1]]
                    tri[:,:,3:6]*=-1.
                    cross*=-1.
            bad=np.einsum("ij,ij->i",cross,tri[:,:,3:6].mean(1))<0.
            if bad.any():
                n=cross[bad]
                tri[bad,:,3:6]=(n/np.linalg.norm(n,axis=1,keepdims=True))[:,None,:]
            if group in pivots:
                v[:,:3]-=pivots[group]
            for start in range(0,len(v),BATCH_TRIANGLES*3):
                meshes[group].append(append_batch(glb,v[start:start+BATCH_TRIANGLES*3],ids[mat]))
            count+=len(v)//3
        assert {"body",*(f"wheel{i}" for i in range(4))} <= meshes.keys()
        if not count:
            raise ValueError(f"{scene.name} LOD{lod} is empty")
        for group,primitives in meshes.items():
            translation=pivots[group].tolist() if group in pivots else None
            glb.mesh(f"LOD{lod}/{group}",primitives,translation)
        print(f"{scene.name} LOD{lod}: {count:,} triangles, {len(meshes)} groups",flush=True)
    # Convert the complete locator basis back to chassis coordinates.
    axis=Matrix(((1.,0.,0.,0.),(0.,0.,1.,-ride),(0.,-1.,0.,0.),(0.,0.,0.,1.)))
    for obj in scene.objects:
        if obj.type!="EMPTY" or not obj.get("relay_optic"):
            continue
        matrix=axis@obj.matrix_world
        for lod in range(3):
            glb.document["scenes"][0]["nodes"].append(len(glb.document["nodes"]))
            glb.document["nodes"].append({"name":f"Optics/{lod}/{obj['relay_optic']}",
                "matrix":[matrix[row][column] for column in range(4) for row in range(4)]})
    glb.save(path)
    print(f"{path.name}: {path.stat().st_size/2**20:.1f} MiB",flush=True)


if __name__=="__main__":
    export(Path(sys.argv[sys.argv.index("--")+1]).resolve())
