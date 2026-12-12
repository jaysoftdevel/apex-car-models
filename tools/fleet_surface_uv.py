"""Map collapsed texture charts to chassis-local coordinates and preserve usable UVs."""

import numpy as np

from fleet_surface_materials import read_accessor


# The positive box projections preserve the orientation of a front-facing normal.
PROJECTION_AXES = np.array(((2, 1), (0, 2), (0, 1)))
PROJECTION_SIGN = np.array(((-1., 1.), (1., -1.), (1., 1.)))
REPEATS_PER_METRE = 4.


def repair_primitive(writer, primitive):
    attributes = primitive["attributes"]
    original_uv = read_accessor(writer, attributes["TEXCOORD_0"])
    indices = read_accessor(writer, primitive["indices"]).reshape(-1, 3)
    a, b = (original_uv[indices[:, corner]] - original_uv[indices[:, 0]] for corner in (1, 2))
    area = np.abs(a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0])
    span = np.maximum(np.max(np.abs(a), axis=1), np.max(np.abs(b), axis=1))
    collapsed = ~np.isfinite(area) | (area <= np.maximum(1.e-12, 1.e-7 * span * span))
    if not np.any(collapsed):
        return 0

    positions = read_accessor(writer, attributes["POSITION"])
    missing = indices[collapsed]
    hull = positions[missing]
    crosses = np.cross(hull[:, 1] - hull[:, 0], hull[:, 2] - hull[:, 0])
    axes = np.argmax(np.abs(crosses), axis=1)
    outward = crosses[np.arange(len(axes)), axes] >= 0.
    project = np.full(len(indices), -1)
    project[collapsed] = axes * 2 + outward
    # An authored chart vertex keeps its original coordinates. Only vertices
    # reused by another chart or another box face acquire a separate UV corner.
    corners = np.column_stack((indices.ravel(), np.repeat(project, 3)))
    vertices, mapped = np.unique(corners, axis=0, return_inverse=True)
    original, side = vertices.T
    uv = original_uv[original].copy()
    generated = side >= 0
    projection = side[generated] // 2
    points = positions[original[generated]]
    projected = points[np.arange(len(points))[:, None], PROJECTION_AXES[projection]] * PROJECTION_SIGN[projection]
    projected[:, 0] *= np.where(side[generated] % 2, 1., -1.)
    uv[generated] = projected * REPEATS_PER_METRE
    for name in ("POSITION", "NORMAL"):
        data = positions if name == "POSITION" else read_accessor(writer, attributes[name])
        attributes[name] = writer.accessor(data[original], 3, 5126, bounds=name == "POSITION")
    attributes["TEXCOORD_0"] = writer.accessor(uv, 2, 5126)
    primitive["indices"] = writer.accessor(mapped, 1, 5123 if len(vertices) <= 65536 else 5125)
    return len(missing)


def uses_texture(material):
    pbr = material.get("pbrMetallicRoughness", {})
    coat = material.get("extensions", {}).get("KHR_materials_clearcoat", {})
    return (any(key in material for key in ("normalTexture", "occlusionTexture", "emissiveTexture")) or
            any(key in pbr for key in ("baseColorTexture", "metallicRoughnessTexture")) or
            any(key in coat for key in ("clearcoatTexture", "clearcoatRoughnessTexture", "clearcoatNormalTexture")))


def repair_surface_uvs(writer):
    document = writer.document
    count = 0
    for node in document["nodes"]:
        if "mesh" not in node or not node["name"].startswith(("LOD0/", "LOD1/", "LOD2/")):
            continue
        for primitive in document["meshes"][node["mesh"]]["primitives"]:
            material = document["materials"][primitive["material"]]
            if uses_texture(material):
                count += repair_primitive(writer, primitive)
    return count
