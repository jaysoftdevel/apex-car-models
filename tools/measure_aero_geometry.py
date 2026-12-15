"""Measure projected exterior surfaces in the packaged LOD0 vehicle GLBs.

Run with NumPy and Pillow. The generated header keeps geometry analysis outside
the game. The aerodynamic model supplies the pressure coefficients at runtime.
"""

import argparse
import json
from pathlib import Path
import struct

import numpy as np
from PIL import Image, ImageDraw


EXTERIOR = {
    'body', 'chassis_liner', 'hood_trim', 'rear_deck', 'bumper_front', 'bumper_rear',
    'skirt_neg', 'skirt_pos', 'headlamp_neg', 'headlamp_pos', 'taillamp_neg',
    'taillamp_pos', 'windshield', 'window_rear', 'window_side_neg', 'window_side_pos',
}
PIXELS_PER_METRE = 150
INDEX_TYPES = {5121: 'u1', 5123: '<u2', 5125: '<u4'}


def mesh_groups(path):
    data = path.read_bytes()
    magic, version, byte_count, json_size, chunk = struct.unpack_from('<4sIII4s', data)
    if (magic, version, byte_count, chunk) != (b'glTF', 2, len(data), b'JSON'):
        raise ValueError(f'Unsupported GLB {path}')
    document = json.loads(data[20:20 + json_size])
    binary = 28 + json_size
    nodes = document['nodes']

    def values(index, width, dtype):
        accessor = document['accessors'][index]
        view = document['bufferViews'][accessor['bufferView']]
        size = np.dtype(dtype).itemsize
        offset = binary + view.get('byteOffset', 0) + accessor.get('byteOffset', 0)
        return np.ndarray((accessor['count'], width), dtype, data, offset,
                          strides=(view.get('byteStride', size * width), size))

    groups = {}
    front_hub = rear_hub = None
    for node in nodes:
        if not node['name'].startswith('LOD0/'):
            continue
        group = node['name'][5:]
        offset = np.array(node.get('translation', [0., 0., 0.]))
        if group == 'wheel0':
            front_hub = float(offset[2])
        if group == 'wheel2':
            rear_hub = float(offset[2])
        if group not in EXTERIOR and group != 'wing':
            continue
        if any(key in node for key in ('matrix', 'rotation', 'scale')):
            raise ValueError(f'Expected an authored LOD0 position in {path}, {group}')
        batches = []
        for primitive in document['meshes'][node['mesh']]['primitives']:
            if primitive.get('mode', 4) != 4:
                raise ValueError(f'Expected triangles in {path}, {group}')
            positions = values(primitive['attributes']['POSITION'], 3, '<f4') + offset
            if 'indices' in primitive:
                index = primitive['indices']
                dtype = INDEX_TYPES[document['accessors'][index]['componentType']]
                positions = positions[values(index, 1, dtype).ravel()]
            batches.append(positions.reshape(-1, 3, 3))
        groups[group] = np.concatenate(batches)
    if front_hub is None or rear_hub is None or front_hub <= rear_hub:
        raise ValueError(f'Invalid front and rear hubs in {path}')
    return groups, front_hub, rear_hub


def silhouette(triangles, axes):
    scale = PIXELS_PER_METRE
    points = triangles[:, :, axes]
    origin = np.floor(points.min(axis=(0, 1)) * scale).astype(int) - 1
    pixels = np.rint(points * scale).astype(int) - origin
    sides = tuple(pixels.max(axis=(0, 1)) + 2)
    raster = Image.new('1', sides)
    canvas = ImageDraw.Draw(raster)
    for triangle in pixels.reshape(-1, 6).tolist():
        canvas.polygon(triangle, fill=1)
    rows, columns = np.nonzero(np.asarray(raster))
    return (columns + origin[0]) / scale, (rows + origin[1]) / scale


def planar_section(points, left, right, y):
    x, z = points
    keep = (z >= left) & (z <= right)
    count = np.count_nonzero(keep)
    if not count:
        raise ValueError('Missing bodywork in an aerodynamic section')
    return (count / PIXELS_PER_METRE**2, float(z[keep].mean()), y)


def measure(path):
    groups, front_hub, rear_hub = mesh_groups(path)
    exterior = np.concatenate([groups[group] for group in sorted(EXTERIOR & groups.keys())])
    centres = exterior.mean(axis=1)
    bottom, roof = np.quantile(exterior[:, :, 1], [.02, .99])
    lower = centres[:, 1] < bottom + (roof - bottom) * .32
    plan = silhouette(exterior[lower], (0, 2))
    sx, sy = silhouette(exterior, (2, 1))
    middle = (front_hub + rear_hub) * .5
    sides = []
    for mask in (sx >= middle, sx < middle):
        sides.append((np.count_nonzero(mask) / PIXELS_PER_METRE**2, float(sx[mask].mean()), float(sy[mask].mean())))
    front = planar_section(plan, front_hub, float('inf'), float(bottom + .045))
    floor = planar_section(plan, rear_hub, front_hub, float(bottom + .025))
    diffuser = planar_section(plan, -float('inf'), rear_hub, float(bottom + .065))
    frontal, heights = silhouette(exterior, (0, 1))
    body = (frontal.size / PIXELS_PER_METRE**2, float(sx.mean()), float(heights.mean()))

    wing_section = (0., 0., 0.)
    span = incidence = 0.
    if 'wing' in groups:
        wing = groups['wing']
        vectors = np.cross(wing[:, 1] - wing[:, 0], wing[:, 2] - wing[:, 0])
        projected = np.abs(vectors[:, 1])
        foil = projected > .6 * np.linalg.norm(vectors, axis=1)
        x, z = silhouette(wing[foil], (0, 2))
        thickness_excluded = wing[foil].mean(axis=1)
        span = float(x.max() - x.min())
        # The chord rises toward the rear for positive downforce incidence.
        slope = np.clip(vectors[foil, 2] / vectors[foil, 1], -1., 1.)
        incidence = float(np.degrees(np.arctan(np.average(slope, weights=projected[foil]))))
        wing_section = (x.size / PIXELS_PER_METRE**2, float(z.mean()),
                        float(np.average(thickness_excluded[:, 1], weights=projected[foil])))
    return (body, front, floor, diffuser, wing_section, *sides), span, incidence


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('models', type=Path)
    parser.add_argument('header', type=Path)
    args = parser.parse_args()
    rows = []
    def floats(values):
        return ', '.join(f'{value + 0.:.4f}f' for value in values)
    for path in sorted(args.models.glob('*.glb')):
        panels, span, incidence = measure(path)
        points = ', '.join('{' + floats(panel) + '}' for panel in panels)
        rows.append(f'    {{"{path.stem}", {{{{{points}}}}}, {floats((span, incidence))}}},')
    header = '''// Generated by tools/measure_aero_geometry.py from the shipped vehicle meshes.
#pragma once

#include <array>
#include <string_view>

namespace relay::vehicle_detail {

struct AeroProjection { float area, station, height; };
struct VehicleAeroGeometry {
    std::string_view model;
    // Frontal body, nose underside, floor, tail underside, wing, and side panels.
    std::array<AeroProjection,7> projections;
    float wingSpan, wingIncidenceDegrees;
};

'''
    args.header.write_text(header + f'inline constexpr std::array<VehicleAeroGeometry,{len(rows)}> vehicleAeroGeometry{{{{\n' +
                           '\n'.join(rows) + '\n}};\n\n} // namespace relay::vehicle_detail\n', encoding='utf-8')


if __name__ == '__main__':
    main()
