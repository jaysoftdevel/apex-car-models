"""Read the calibrated fleet meshes and repair the exterior geometry before the optics bake."""
from collections import defaultdict
from dataclasses import dataclass
import json
import struct

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree

from export_mustang import Glb
from export_nsx import append_batch

EXTERIOR = {"body", "hood_trim", "rear_deck", "bumper_front", "bumper_rear",
            "skirt_neg", "skirt_pos", "windshield", "window_side_neg", "window_side_pos",
            "window_rear", "window_roof"}
OPTICAL = {"Daytime ring", "Head lens", "Head reflector", "Tail lens", "Tail glass",
           "Fluted lens", "Fluted tail glass", "Reverse lens", "Stop lens", "Indicator lens"}
SHELL_PAINT = ("Paint", "Coated trim", "Carbon", "Satin exterior")


@dataclass
class Part:
    group: str
    material: int
    triangles: np.ndarray
    pivot: list | None = None


class VehicleFile:
    """The game's rigid GLBs use indexed triangles and metre-scale chassis coordinates."""

    def __init__(self, path):
        raw = path.read_bytes()
        magic, version, _, size, tag = struct.unpack_from("<4sIII4s", raw)
        if (magic, version, tag) != (b"glTF", 2, b"JSON"):
            raise ValueError(f"{path} is not a calibrated vehicle GLB")
        self.document = json.loads(raw[20:20+size])
        self.binary = memoryview(raw)[28+size:]
        self.materials = self.document["materials"]

    def buffer(self, index):
        view = self.document["bufferViews"][index]
        start = view.get("byteOffset", 0)
        return self.binary[start:start+view["byteLength"]]

    def accessor(self, index):
        item = self.document["accessors"][index]
        width = {"SCALAR":1, "VEC2":2, "VEC3":3}[item["type"]]
        dtype = {5126:"<f4", 5123:"<u2", 5125:"<u4"}[item["componentType"]]
        data = np.frombuffer(self.buffer(item["bufferView"]), dtype, item["count"]*width,
                             item.get("byteOffset", 0))
        return data.reshape(-1, width)

    def parts(self, level):
        prefix = f"LOD{level}/"
        for node in self.document["nodes"]:
            if not node["name"].startswith(prefix):
                continue
            for primitive in self.document["meshes"][node["mesh"]]["primitives"]:
                columns = [self.accessor(primitive["attributes"][name])
                           for name in ("POSITION", "NORMAL", "TEXCOORD_0")]
                selected = self.accessor(primitive["indices"]).reshape(-1, 3)
                yield Part(node["name"][5:], primitive["material"],
                           np.column_stack(columns)[selected], node.get("translation"))

    def writer(self):
        glb = Glb()
        for image in self.document["images"]:
            glb.texture(bytes(self.buffer(image["bufferView"])), image["mimeType"], image["name"])
        glb.document["extensionsUsed"] = list(self.document["extensionsUsed"])
        glb.document["materials"] = [dict(material) for material in self.materials]
        return glb


def save_parts(glb, level, parts):
    grouped = defaultdict(list)
    pivots = {}
    for part in parts:
        grouped[part.group, part.material].append(part.triangles)
        if part.pivot is not None:
            pivots[part.group] = part.pivot
    nodes = defaultdict(list)
    count = 0
    for (group, material), chunks in sorted(grouped.items()):
        triangles = np.concatenate(chunks)
        points = np.round(triangles[:,:,:3],5)
        cross = np.cross(points[:,1]-points[:,0],points[:,2]-points[:,0])
        areas = np.linalg.norm(cross,axis=1)
        keep = np.isfinite(areas) & (areas>1.e-9)
        triangles = triangles[keep]
        face = cross[keep]/areas[keep,None]
        normals = triangles[:,:,3:6]
        lengths = np.linalg.norm(normals,axis=2)
        invalid = ~np.isfinite(lengths) | (lengths<.1) | (np.einsum("ijk,ik->ij",normals,face)<-.01)
        normals[:]=np.where(invalid[:,:,None],face[:,None,:],normals/np.maximum(lengths[:,:,None],1.e-9))
        count += len(triangles)
        # Keep each vertex/index stream 16-bit. Do not mix parts with different damage transforms.
        for start in range(0, len(triangles), 19998):
            batch = triangles[start:start+19998].reshape(-1, 8)
            nodes[group].append(append_batch(glb, batch, material))
    for group, primitives in nodes.items():
        glb.mesh(f"LOD{level}/{group}", primitives, pivots.get(group))
    return count


def drop_old_overlays(triangles):
    """The previous bolt-on lamps were single radial fans projected above the model."""
    points, packed = np.unique(np.round(triangles[:,:,:3], 5).reshape(-1, 3), axis=0, return_inverse=True)
    faces = packed.reshape(-1, 3)
    graph = coo_matrix((np.ones(faces.size, np.uint8), (faces.ravel(), np.roll(faces,1,axis=1).ravel())),
                       shape=(len(points), len(points))).tocsr()
    _, labels = connected_components(graph, directed=False)
    keep = np.ones(len(faces), dtype=bool)
    by_island = labels[faces[:,0]]
    for island in np.unique(by_island):
        mask = by_island == island
        local = faces[mask]
        if 9 <= len(local) <= 23 and np.bincount(local.ravel()).max() >= .88*len(local):
            keep[mask] = False
    return triangles[keep]


def cleaned_parts(source, level, surround, body_mat):
    for part in source.parts(level):
        name = source.materials[part.material]["name"]
        if part.group.startswith("signal_"):
            continue
        if part.group.startswith(("headlamp_", "taillamp_")):
            part.triangles = drop_old_overlays(part.triangles)
            # Retain the original moulding as a passive surround. The new apertures
            # define the only luminous surfaces.
            if name in OPTICAL:
                part.material = surround
        elif part.group in EXTERIOR and name in OPTICAL:
            part.material = body_mat if name in {"Head lens", "Fluted lens"} else surround
        if len(part.triangles):
            yield part


def near_wheel_sweeps(parts, wheels, materials):
    """Give the outer fender lip clearance over the original wheel rig."""
    lengths = [len(part.triangles)*3 for part in parts]
    flat = np.concatenate([part.triangles[:,:,:3].reshape(-1,3) for part in parts])
    points, packed = np.unique(flat, axis=0, return_inverse=True)
    adjustable = np.zeros(len(points),dtype=bool)
    offset = 0
    for part,size in zip(parts,lengths):
        if (part.group in EXTERIOR and not part.group.startswith(("window","windshield")) and
            materials[part.material]["name"].startswith(SHELL_PAINT)):
            adjustable[packed[offset:offset+size]]=True
        offset+=size
    lift = np.zeros(len(points),np.float32)
    for corner, (center, width, radius) in wheels.items():
        off = points-center
        outer = off[:,0]*(1 if corner%2 else -1)
        near = adjustable & (outer>width*.55) & (outer<width+.19) & (off[:,1]>-.022)
        for angle in ((-.50, -.25, 0., .25, .50) if corner<2 else (0.,)):
            across=off[:,0]*np.cos(angle)-off[:,2]*np.sin(angle)
            longitudinal=off[:,2]*np.cos(angle)+off[:,0]*np.sin(angle)
            upper=np.sqrt(np.maximum(0.,(radius+.010)**2-longitudinal**2))+.021
            hit=near & (np.abs(across)<width+.010) & (np.abs(longitudinal)<radius+.010)
            lift=np.maximum(lift,np.where(hit,upper-off[:,1],0.))
    # Transfer the correction to every material sharing the fender edge.
    points[:,1]+=np.clip(lift,0.,.038)
    fixed=np.split(points[packed],np.cumsum(lengths)[:-1])
    for part,p in zip(parts,fixed):
        part.triangles[:,:,:3]=p.reshape(-1,3,3)


def reduce_flat_panels(points, faces, slots, level):
    """Collapse short edges on flat mid/far surfaces while locking each seam."""
    if not level:
        return
    triangle=points[faces]
    normals=np.cross(triangle[:,1]-triangle[:,0],triangle[:,2]-triangle[:,0])
    normals/=np.maximum(np.linalg.norm(normals,axis=1)[:,None],1.e-9)
    directed=np.column_stack((faces.ravel(),np.roll(faces,-1,axis=1).ravel()))
    edges,index,count=np.unique(np.sort(directed,axis=1),axis=0,return_inverse=True,return_counts=True)
    order=np.argsort(index,kind="stable")
    pair=np.r_[0,np.cumsum(count)[:-1]][count==2]
    first,second=order[pair]//3,order[pair+1]//3
    coherent=np.zeros(len(edges),dtype=bool)
    coherent[count==2]=(slots[first]==slots[second]) & (np.einsum("ij,ij->i",normals[first],normals[second])>.992)
    protected=np.zeros(len(points),dtype=bool)
    protected[edges[~coherent]]=True
    length=np.linalg.norm(points[edges[:,0]]-points[edges[:,1]],axis=1)
    nearby=coherent & ~np.any(protected[edges],axis=1) & (length<(.026 if level==1 else .043))
    candidates=np.flatnonzero(nearby)
    candidates=candidates[np.argsort(length[candidates])]
    face_order=np.argsort(faces.ravel(),kind="stable")
    face_spans=np.r_[0,np.cumsum(np.bincount(faces.ravel(),minlength=len(points)))]
    for edge in candidates:
        a,b=edges[edge]
        if protected[a] or protected[b]:
            continue
        def incident(point):
            return face_order[face_spans[point]:face_spans[point+1]]//3
        left,right=incident(a),incident(b)
        common=np.intersect1d(faces[left].ravel(),faces[right].ravel())
        if len(common)!=4:
            continue
        patch=np.setxor1d(left,right)
        proposed=points[faces[patch]].copy()
        middle=(points[a]+points[b])*.5
        proposed[(faces[patch]==a)|(faces[patch]==b)]=middle
        cross=np.cross(proposed[:,1]-proposed[:,0],proposed[:,2]-proposed[:,0])
        size=np.linalg.norm(cross,axis=1)
        if np.any(size<1.e-9) or np.any(np.einsum("ij,ij->i",cross,normals[patch])<.90*size):
            continue
        points[a]=points[b]=middle
        protected[faces[np.r_[left,right]]]=True


def relax_surface(points, faces, painted):
    """Relax dense faceting without moving open edges, window seals or creases."""
    triangles=points[faces]
    normals=np.cross(triangles[:,1]-triangles[:,0],triangles[:,2]-triangles[:,0])
    normals/=np.maximum(np.linalg.norm(normals,axis=1)[:,None],1.e-9)
    edges=np.sort(np.column_stack((faces.ravel(),np.roll(faces,-1,axis=1).ravel())),axis=1)
    unique,inverse,counts=np.unique(edges,axis=0,return_inverse=True,return_counts=True)
    order=np.argsort(inverse,kind="stable")
    starts=np.r_[0,np.cumsum(counts)[:-1]][counts==2]
    two=(order[starts]//3,order[starts+1]//3)
    continuous=np.einsum("ij,ij->i",normals[two[0]],normals[two[1]])>.941
    smooth=np.zeros(len(unique),dtype=bool)
    smooth[counts==2]=continuous & painted[two[0]] & painted[two[1]]
    protected=np.zeros(len(points),dtype=bool)
    protected[unique[~smooth]]=True
    a,b=unique[smooth].T
    if not len(a) or protected.all():
        return
    left,right=np.r_[a,b],np.r_[b,a]
    weights=1./np.maximum(.005,np.linalg.norm(points[left]-points[right],axis=1))
    total=np.maximum(.00001,np.bincount(left,weights=weights,minlength=len(points)))
    original=points.copy()
    # Opposite signed passes reduce small creases without shrinking the body.
    for factor in (.27,-.28):
        center=np.stack([np.bincount(left,weights=points[right,k]*weights,minlength=len(points))/total
                         for k in range(3)],axis=1)
        step=(center-points)*factor
        step[protected]=0
        points+=step*np.minimum(1.,.0016/np.maximum(np.linalg.norm(step,axis=1),1.e-8))[:,None]
    offset=points-original
    points[:]=original+offset*np.minimum(1.,.0018/np.maximum(np.linalg.norm(offset,axis=1),1.e-8))[:,None]


def stitch(parts, materials, level):
    """Weld common panel edges, remove duplicate faces, and blend coherent normals."""
    if not parts:
        return
    lengths = [len(part.triangles) for part in parts]
    flat = np.concatenate([part.triangles for part in parts]).reshape(-1, 8)
    points, inv = np.unique(np.round(flat[:,:3], 5), axis=0, return_inverse=True)
    faces = inv.reshape(-1, 3)
    edges = np.sort(np.column_stack((faces.ravel(), np.roll(faces,-1,axis=1).ravel())),axis=1)
    separate, hits = np.unique(edges,axis=0,return_counts=True)
    border = np.unique(separate[hits==1])
    if len(border):
        # Only close submillimetre export cracks. Designed panel breaks and
        # glazing seals have their own geometry and keep their original width.
        pairs = cKDTree(points[border]).query_pairs(.00085, output_type="ndarray")
        if len(pairs):
            size = len(border)
            graph = coo_matrix((np.ones(len(pairs),np.uint8),pairs.T),shape=(size,size)).tocsr()
            groups, family = connected_components(graph, directed=False)
            merged = np.stack([np.bincount(family,weights=points[border,k],minlength=groups)
                               for k in range(3)],axis=1)
            merged /= np.bincount(family,minlength=groups)[:,None]
            points[border] = merged[family]
    points, renumber = np.unique(np.round(points, 5), axis=0, return_inverse=True)
    inv = renumber[inv]
    faces = inv.reshape(-1, 3)
    painted=np.concatenate([np.full(len(part.triangles),
                           materials[part.material]["name"].startswith(SHELL_PAINT)) for part in parts])
    relax_surface(points,faces,painted)
    slots=np.repeat(np.arange(len(parts)),lengths)
    reduce_flat_panels(points,faces,slots,level)
    points,renumber=np.unique(np.round(points,5),axis=0,return_inverse=True)
    inv=renumber[inv]
    faces=inv.reshape(-1,3)
    flat[:,:3] = points[inv]
    sorted_faces = np.sort(faces, axis=1)
    _, first = np.unique(sorted_faces, axis=0, return_index=True)
    include = np.zeros(len(faces),dtype=bool)
    include[first] = True
    p = flat[:,:3].reshape(-1,3,3)
    areas = np.linalg.norm(np.cross(p[:,1]-p[:,0],p[:,2]-p[:,0]), axis=1)
    include &= areas>1.e-9

    # Group only compatible normals on the same position, including across
    # separately damageable panels. Hard edges and the glass line stay defined.
    normals = flat[:,3:6]
    finite = np.isfinite(normals).all(axis=1)
    normals[~finite] = 0
    weights = np.repeat(np.minimum(areas,.0014), 3)
    def average(chosen):
        summed = np.stack([np.bincount(inv[chosen], weights=(normals[:,k]*weights)[chosen],
                                   minlength=len(points)) for k in range(3)], axis=1)
        return summed/np.maximum(np.linalg.norm(summed,axis=1)[:,None],1.e-9)
    paint = np.repeat(painted,3)
    averaged = average(paint & np.repeat(include,3))[inv]
    parallel = np.einsum("ij,ij->i",normals,averaged)>.948
    selected = paint & parallel
    normals[selected] = normals[selected]*.24+averaged[selected]*.76
    normals /= np.maximum(np.linalg.norm(normals,axis=1)[:,None],1.e-9)
    for part, triangles, valid in zip(parts, np.split(flat.reshape(-1,3,8), np.cumsum(lengths)[:-1]),
                                      np.split(include, np.cumsum(lengths)[:-1])):
        part.triangles = triangles[valid]


def wheel_rig(parts, materials):
    result = {}
    for part in parts:
        if len(part.group)==6 and part.group.startswith("wheel") and materials[part.material]["name"]=="Tire":
            coords = part.triangles[:,:,:3]
            width = float(np.max(np.abs(coords[:,:,0])))
            radius = float(np.linalg.norm(coords[:,:,1:3],axis=2).max())
            result[int(part.group[-1])] = (np.array(part.pivot,np.float32), width, radius)
    if len(result)!=4:
        raise ValueError("A calibrated tire rig must have four hubs")
    return result
