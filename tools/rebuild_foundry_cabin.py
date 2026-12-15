"""Rebuild the Foundry GT cockpit without re-exporting exterior geometry.

Open the Foundry GT studio project with Blender and run this script with the
installed Foundry GLB path followed by an output GLB path after `--`.
"""

from argparse import ArgumentParser
from collections import defaultdict
from pathlib import Path
import sys

import bpy
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from export_foundry_gt import (LOD, classified, object_triangles, planar_uv,
                               position_cockpit_control, simplify, steering_pivot)
from export_mustang import Glb
from fleet_mesh import Part, VehicleFile, save_parts


def bake_cabin(materials):
    source = bpy.data.collections['FOUNDRY GT']
    cabin, = [layer for layer in source.children if layer.name.startswith('05')]
    ids = {material['name']: index for index, material in enumerate(materials)}
    deps = bpy.context.evaluated_depsgraph_get()
    buckets = defaultdict(list)
    for obj in sorted(cabin.all_objects, key=lambda item: item.name):
        if obj.type not in {'MESH', 'CURVE', 'FONT'} or obj.hide_render:
            continue
        triangles, slots, _ = object_triangles(obj, deps)
        position_cockpit_control(obj.name, triangles)
        for slot in np.unique(slots):
            material = obj.material_slots[int(slot)].material if len(obj.material_slots) > slot else None
            group, finish, budget = classified(obj, material.name if material else '', '05')
            if budget != 'cabin':
                raise ValueError(f'Unexpected Foundry cockpit part {obj.name} ({group}/{budget})')
            buckets[group, ids[finish]].append(triangles[slots == slot])

    assets = {key: np.concatenate(chunks) for key, chunks in buckets.items()}
    bpy.data.materials.new('Foundry LOD slot')
    baked = Glb()
    for level, ratio in enumerate(LOD['cabin']):
        previous_ratio = LOD['cabin'][level - 1] if level else 1.
        parts = []
        for key, faces in sorted(assets.items()):
            group, finish = key
            reduced = simplify([faces], ratio / previous_ratio, False, False)[0]
            if not len(reduced):
                continue
            assets[key] = reduced
            triangles = reduced.copy()
            planar_uv(triangles)
            pivot = steering_pivot() if group == 'steering' else None
            if pivot is not None:
                triangles[:, :, :3] -= np.float32(pivot)
            parts.append(Part(group, finish, triangles, pivot))
        count = save_parts(baked, level, parts)
        print(f'Foundry cockpit LOD{level}: {count:,} triangles', flush=True)
    return baked


def replace_cabin(original, baked, path):
    document = original.document
    updated = baked.document
    nodes = {node['name']: node for node in document['nodes']}
    replaced = {}
    for new_node in updated['nodes']:
        node = nodes[new_node['name']]
        if 'translation' in new_node:
            node['translation'] = new_node['translation']
        before = document['meshes'][node['mesh']]['primitives']
        after = updated['meshes'][new_node['mesh']]['primitives']
        if [item['material'] for item in before] != [item['material'] for item in after]:
            raise ValueError(f'Changed material slots on {node["name"]}')
        for old_part, new_part in zip(before, after):
            old_fields = old_part['attributes'] | {'INDICES': old_part['indices']}
            new_fields = new_part['attributes'] | {'INDICES': new_part['indices']}
            if old_fields.keys() != new_fields.keys():
                raise ValueError(f'Changed vertex layout on {node["name"]}')
            for field, index in old_fields.items():
                old_access = document['accessors'][index]
                new_access = updated['accessors'][new_fields[field]]
                source_view = updated['bufferViews'][new_access['bufferView']]
                start = source_view['byteOffset']
                end = start + source_view['byteLength']
                view = old_access['bufferView']
                replaced[view] = baked.binary[start:end]
                document['accessors'][index] = new_access | {'bufferView': view}

    output = Glb()
    output.document = document
    output.document['buffers'] = []
    for index, view in enumerate(output.document['bufferViews']):
        payload = replaced[index] if index in replaced else original.buffer(index)
        output.binary.extend(bytes(-len(output.binary) % 4))
        view['byteOffset'] = len(output.binary)
        view['byteLength'] = len(payload)
        output.binary.extend(payload)
    output.save(path)


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument('source_glb', type=Path)
    parser.add_argument('output_glb', type=Path)
    args = parser.parse_args(sys.argv[sys.argv.index('--') + 1:])
    original = VehicleFile(args.source_glb)
    if original.document['asset'].get('generator') != 'Apex Relay Foundry GT authoring export':
        raise ValueError(f'{args.source_glb} was not generated from the Foundry GT studio model')
    replace_cabin(original, bake_cabin(original.materials), args.output_glb)


if __name__ == '__main__':
    main()
