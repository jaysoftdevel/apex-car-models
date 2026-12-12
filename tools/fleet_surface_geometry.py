"""Fair the calibrated vehicle body without disturbing fitted components or distance LOD budgets."""

from dataclasses import dataclass

from mathutils.bvhtree import BVHTree
import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components

from fleet_mesh import EXTERIOR, wheel_rig


SHELL_GROUPS = {"body", "hood_trim", "rear_deck", "bumper_front", "bumper_rear", "skirt_neg", "skirt_pos"}
SHELL_FINISHES = ("Paint", "Satin exterior", "Carbon", "Coated trim")


@dataclass
class ShellPrimitive:
    node: int
    primitive: int
    group: str
    finish: int
    positions: np.ndarray
    normals: np.ndarray
    uv: np.ndarray
    indices: np.ndarray


def shell_primitives(source, level):
    prefix = f"LOD{level}/"
    for node_index, node in enumerate(source.document["nodes"]):
        if not node["name"].startswith(prefix):
            continue
        group = node["name"][len(prefix):]
        if group not in SHELL_GROUPS:
            continue
        mesh = source.document["meshes"][node["mesh"]]
        for primitive_index, primitive in enumerate(mesh["primitives"]):
            name = source.materials[primitive["material"]]["name"]
            finish = next((index for index, stem in enumerate(SHELL_FINISHES) if name.startswith(stem)), None)
            if finish is None:
                continue
            positions, normals, uv = (source.accessor(primitive["attributes"][attribute])
                                      for attribute in ("POSITION", "NORMAL", "TEXCOORD_0"))
            indices = source.accessor(primitive["indices"]).reshape(-1, 3)
            yield ShellPrimitive(node_index, primitive_index, group, finish, positions, normals, uv, indices)


def unit(vectors):
    return vectors / np.maximum(np.linalg.norm(vectors, axis=-1, keepdims=True), 1.e-10)


def face_normals(triangles):
    return unit(np.cross(triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0]))


def corner_angles(triangles):
    first = np.roll(triangles, -1, axis=1) - triangles
    second = np.roll(triangles, -2, axis=1) - triangles
    dot = np.einsum("ijk,ijk->ij", first, second)
    area = np.linalg.norm(np.cross(first, second), axis=-1)
    return np.arctan2(area, dot).ravel()


def smooth_edges(points, authored, finishes, geometric):
    corner_index = np.arange(len(points))
    next_corner = (corner_index // 3) * 3 + (corner_index + 1) % 3
    # The export duplicates corners at UV islands and between primitive batches.
    # Match their positions for adjacency without moving a single original vertex.
    _, ids = np.unique(np.round(points, 5), return_inverse=True, axis=0)
    forward = ids <= ids[next_corner]
    endpoints = np.column_stack((np.where(forward, corner_index, next_corner),
                                 np.where(forward, next_corner, corner_index)))
    _, inverse, count = np.unique(ids[endpoints], return_inverse=True, return_counts=True, axis=0)
    pair_start = (np.cumsum(count) - count)[count == 2]
    order = np.argsort(inverse, kind="stable")
    first, second = order[pair_start], order[pair_start + 1]
    a, b = first // 3, second // 3
    same_finish = finishes[a] == finishes[b]
    face_match = np.einsum("ij,ij->i", geometric[a], geometric[b]) >= .8829
    corner_match = np.all(np.einsum("ijk,ijk->ij", authored[endpoints[first]], authored[endpoints[second]]) >= .9272,
                          axis=1)
    accept = same_finish & face_match & corner_match
    return endpoints, first[accept], second[accept]


def fair_normals(triangles, authored, geometric, endpoints, first, second):
    # Connect each continuous corner fan independently. Two surfaces sharing a
    # vertex only, a hard styling edge, or a non-manifold edge remain separate.
    fan_a, fan_b = endpoints[first].ravel(), endpoints[second].ravel()
    count = len(authored)
    joins = coo_matrix((np.ones(len(fan_a), np.uint8), (fan_a, fan_b)), shape=(count, count)).tocsr()
    fans, fan = connected_components(joins, directed=False)
    normal = unit(authored * .92 + np.repeat(geometric, 3, axis=0) * .08)
    weights = corner_angles(triangles)
    combined = np.column_stack([np.bincount(fan, weights=weights * component, minlength=fans)
                                for component in normal.T])
    shared = unit(combined)[fan]
    coherent = (np.bincount(fan, minlength=fans)[fan] > 1) & \
        (np.einsum("ij,ij->i", shared, authored) > .84) & \
        (np.einsum("ij,ij->i", shared, np.repeat(geometric, 3, axis=0)) > .10)
    return np.where(coherent[:, None], shared, authored).astype(np.float32)


class ExteriorClearance:
    """Keep the new samples clear of nearby fitted trim and stacked shell layers."""

    def __init__(self, parts):
        guarded = [part.triangles[:, :, :3] for part in parts if part.group in EXTERIOR or
                   part.group.startswith(("headlamp_", "taillamp_", "signal_", "mirror"))]
        points, indices = np.unique(np.concatenate(guarded).reshape(-1, 3), return_inverse=True, axis=0)
        self.triangles = points[indices.reshape(-1, 3)]
        self.tree = BVHTree.FromPolygons(points.tolist(), indices.reshape(-1, 3).tolist(), all_triangles=True)

    def permits(self, center, moved, support, opposite):
        # Inspect the bowed edge and both inner faces of the resulting patch,
        # allowing adjacent surface triangles joined to the original support.
        travel = np.linalg.norm(moved - center)
        for sample in (moved, moved * .64 + opposite[0] * .36, moved * .64 + opposite[1] * .36):
            for _, _, face, _ in self.tree.find_nearest_range(sample, .011 + travel):
                candidate = self.triangles[face]
                shares_corner = np.any(np.max(np.abs(candidate[:, None] - support[None, :]), axis=2) < .00004)
                if not shares_corner:
                    return False
        return True


def curved_midpoints(triangles, normal, geometric, endpoints, first, second, wheels, clearance, budget):
    """Split long curved edges shared by two faces. Keep one split per triangle."""
    result = {}
    if not len(first):
        return result
    points = triangles.reshape(-1, 3)
    a, b = ((points[endpoints[first]] + points[endpoints[second]]) * .5).transpose(1, 0, 2)
    na, nb = unit(normal[endpoints[first]] + normal[endpoints[second]]).transpose(1, 0, 2)
    edge = b - a
    midpoint = (a + b) * .5
    length = np.linalg.norm(edge, axis=1)
    bend = np.einsum("ij,ij->i", na, nb)
    # The cubic edge uses tangent planes at both vertices. Its midpoint matches
    # on either triangle and its maximum offset scales with face and edge size.
    da = np.einsum("ij,ij->i", edge, na)
    db = np.einsum("ij,ij->i", edge, nb)
    offset = .125 * (db[:, None] * nb - da[:, None] * na)
    magnitude = np.linalg.norm(offset, axis=1)
    front, back = first // 3, second // 3
    front_corner, back_corner = (first + 2) % 3, (second + 2) % 3
    distances = [np.linalg.norm(np.cross(triangles[face, corner] - a, edge), axis=1)
                 / np.maximum(length, 1.e-9) for face, corner in ((front, front_corner), (back, back_corner))]
    shallow = np.minimum(*distances)
    reach = np.minimum(.006, np.minimum(length * .065, shallow * .17))
    displacement = offset * np.minimum(1., reach / np.maximum(magnitude, 1.e-9))[:, None]
    # A new sample must stay within the original shell envelope and outside the
    # axle fitment envelope. Border, aperture and non-manifold edges never split.
    midpoints = np.clip(midpoint + displacement, points.min(axis=0), points.max(axis=0))
    worthwhile = ((length >= .06) & (bend >= .42) & (bend <= .998) &
                  (np.linalg.norm(midpoints - midpoint, axis=1) >= .00048))
    for center, width, radius in wheels.values():
        distance = midpoints - center
        inside_arch = ((np.abs(distance[:, 0]) < width + .060) &
                       (np.linalg.norm(distance[:, 1:], axis=1) < radius + .070))
        worthwhile &= ~inside_arch
    # Reject warped slivers, mixed winding, and back-facing projected patches.
    for corners, face in ((first, front), (second, back)):
        start = corners % 3
        i, j, k = (triangles[face, (start + n) % 3] for n in range(3))
        face_before = geometric[face]
        face_left = unit(np.cross(midpoints - i, k - i))
        face_right = unit(np.cross(j - midpoints, k - midpoints))
        worthwhile &= ((np.einsum("ij,ij->i", face_left, face_before) > .963) &
                       (np.einsum("ij,ij->i", face_right, face_before) > .963))
    score = np.linalg.norm(displacement, axis=1) * np.sqrt(length)
    candidates = np.flatnonzero(worthwhile)
    for i in candidates[np.argsort(-score[candidates], kind="stable")]:
        face_a, face_b = int(front[i]), int(back[i])
        if face_a in result or face_b in result:
            continue
        support = triangles[[face_a, face_b]].reshape(-1, 3)
        opposite = (triangles[face_a, front_corner[i]], triangles[face_b, back_corner[i]])
        if not clearance.permits(midpoint[i], midpoints[i], support, opposite):
            continue
        result[face_a] = (int(first[i] % 3), midpoints[i])
        result[face_b] = (int(second[i] % 3), midpoints[i])
        if len(result) >= budget:
            break
    return result


def write_primitive(writer, part, normals, refinements):
    nodes = writer.document["nodes"]
    primitive = writer.document["meshes"][nodes[part.node]["mesh"]]["primitives"][part.primitive]
    indices = part.indices.astype(np.int64)
    # Keep the original indexed vertex identities and UVs. Recombine corners
    # when a previously shared vertex still belongs to more than one smooth fan.
    index = indices.ravel()
    sums = np.column_stack([np.bincount(index, weights=component, minlength=len(part.normals))
                           for component in normals.T])
    proposed = unit(sums).astype(np.float32)
    consistent = np.einsum("ij,ij->i", proposed[index], normals) > .999
    use_original = ((np.bincount(index[~consistent], minlength=len(part.normals)) > 0) |
                    (np.linalg.norm(proposed, axis=1) < .5))
    smooth = np.where(use_original[:, None], part.normals, proposed)
    if refinements:
        selected = np.fromiter(refinements, dtype=np.int64)
        corner, midpoint = zip(*refinements.values())
        corner = np.asarray(corner)
        i, j, k = (indices[selected, (corner + slot) % 3] for slot in range(3))
        new_index = len(part.positions) + np.arange(len(selected))
        indices[selected] = np.column_stack((i, new_index, k))
        indices = np.concatenate((indices, np.column_stack((new_index, j, k))))
        positions = np.concatenate((part.positions, midpoint))
        uv = np.concatenate((part.uv, (part.uv[i] + part.uv[j]) * .5))
        smooth = np.concatenate((smooth, unit(smooth[i] + smooth[j])))
        primitive["attributes"]["POSITION"] = writer.accessor(positions, 3, 5126, bounds=True)
        primitive["attributes"]["TEXCOORD_0"] = writer.accessor(uv, 2, 5126)
        primitive["indices"] = writer.accessor(indices, 1, 5123 if len(positions) <= 65536 else 5125)
    normal_changes = np.linalg.norm(smooth[:len(part.normals)] - part.normals, axis=1) > .001
    if refinements or np.any(normal_changes):
        primitive["attributes"]["NORMAL"] = writer.accessor(smooth, 3, 5126)
    return np.count_nonzero(normal_changes)


def refine_geometry(source, writer):
    """Improve all three shell LODs in an editable writer cloned from source."""
    changed, splits = [], 0
    for level in range(3):
        parts = list(shell_primitives(source, level))
        if not parts:
            raise ValueError(f"Vehicle has no suitable shell at LOD{level}")
        lengths = np.array([len(part.indices) for part in parts])
        boundaries = np.r_[0, np.cumsum(lengths)]
        triangles = np.concatenate([part.positions[part.indices] for part in parts])
        authored = np.concatenate([part.normals[part.indices] for part in parts]).reshape(-1, 3)
        finishes = np.repeat([part.finish for part in parts], lengths)
        geometric = face_normals(triangles)
        authored = unit(authored)
        endpoints, first, second = smooth_edges(triangles.reshape(-1, 3), authored, finishes, geometric)
        normals = fair_normals(triangles, authored, geometric, endpoints, first, second)
        refinements = {}
        if level == 0:
            all_parts = list(source.parts(level))
            painted_shell_budget = min(1600, 2 * max(1, sum(len(p.triangles) for p in all_parts) // 166))
            refinements = curved_midpoints(triangles, normals, geometric, endpoints, first, second,
                                           wheel_rig(all_parts, source.materials), ExteriorClearance(all_parts),
                                           painted_shell_budget)
        modified = 0
        for i, part in enumerate(parts):
            begin, end = boundaries[i:i + 2]
            local = {face - begin: value for face, value in refinements.items() if begin <= face < end}
            modified += write_primitive(writer, part, normals[begin * 3:end * 3], local)
        changed.append(int(modified))
        splits += len(refinements)
    return {"faired_normals": changed, "close_triangles_added": splits}
