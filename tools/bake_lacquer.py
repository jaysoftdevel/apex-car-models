#!/usr/bin/env python3
"""Rebake the fleet's embedded lacquer, trim and tyre maps. Uses only Python's standard library."""
import argparse
import binascii
import json
import math
from pathlib import Path
import random
import struct
import zlib


def paint_channels(name):
    """Produce a seamless RGB data texture. Roughness is G. Keep R and B neutral."""
    rng = random.Random(name)
    size = 128
    phase = [rng.random() * math.tau for _ in range(4)]
    raw = bytearray()
    for y in range(size):
        raw.append(0)
        v = math.tau * y / size
        for x in range(size):
            u = math.tau * x / size
            peel = (2.1 * math.sin(5*u + 3*v + phase[0]) + 1.7 * math.cos(8*v - 2*u + phase[1])
                    + 1.5 * math.sin(17*u - 9*v + phase[2]) + 0.9 * math.cos(23*v + 8*u + phase[3]))
            g = round(247.0 + peel + rng.uniform(-5.0, 5.0))
            raw.extend((255, min(255, max(0, g)), 255))

    return rgb_png(size,raw)


def rgb_png(size,raw):
    def chunk(tag, data):
        return struct.pack('>I', len(data)) + tag + data + struct.pack('>I', binascii.crc32(tag+data))

    header = struct.pack('>IIBBBBB', size, size, 8, 2, 0, 0, 0)
    return (b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', header)
            + chunk(b'IDAT', zlib.compress(bytes(raw), 9)) + chunk(b'IEND', b''))


def aligned(size):
    return (size + 3) & ~3


def polymer(name, image):
    """Tileable, model-seeded normal field, or a moulded sidewall colour map."""
    rng = random.Random(name+'|'+image)
    sidewall = image == 'Tire sidewall finish'
    tire = image == 'Tire grain'
    size = 128 if sidewall else 256
    height = []
    phase = rng.random()*math.tau
    for y in range(size):
        v = math.tau*y/size
        for x in range(size):
            u = math.tau*x/size
            ridge = max(0., math.cos(31*v+1.6*math.sin(4*u+phase)))**4
            roll = math.cos(11*u-2*v+phase)*math.sin(7*v)
            grain = rng.random()-.5
            height.append(.23*roll+.43*grain+.29*ridge if tire or sidewall else
                          .18*roll+.36*grain+.29*math.sin(27*u+3*math.sin(14*v))*math.cos(33*v-5*u))
    raw = bytearray()
    for y in range(size):
        raw.append(0)
        for x in range(size):
            if sidewall:
                g = round(223+18*height[y*size+x])
                raw.extend((g, g+1, g+3))
                continue
            nx = (height[y*size+(x-1)%size]-height[y*size+(x+1)%size])*.42
            ny = (height[((y-1)%size)*size+x]-height[((y+1)%size)*size+x])*.42
            inv = 127.5/math.sqrt(nx*nx+ny*ny+1)
            raw.extend(round(127.5+component*inv) for component in (nx,ny,1))
    return rgb_png(size,raw)


def bake(path, image):
    data = path.read_bytes()
    magic, version, length, json_size, kind = struct.unpack_from('<4sIII4s', data)
    if (magic, version, length, kind) != (b'glTF', 2, len(data), b'JSON'):
        raise ValueError(f'Unsupported GLB header in {path}')
    split = 20 + json_size
    doc = json.loads(data[20:split])
    maps = [item for item in doc.get('images', []) if item.get('name') == image]
    if not maps:
        return
    binary = data[split+8:]
    if (len(maps) != 1 or maps[0]['mimeType'] != 'image/png' or len(doc['buffers']) != 1
            or struct.unpack_from('<I4s', data, split) != (len(binary), b'BIN\0')
            or doc['buffers'][0]['byteLength'] != len(binary)):
        raise ValueError(f'Unexpected buffer layout in {path}')
    target = doc['bufferViews'][maps[0]['bufferView']]
    start = target.get('byteOffset', 0)
    stop = start + aligned(target['byteLength'])
    if start % 4 or stop > len(binary):
        raise ValueError(f'Misaligned paint input in {path}')
    png = paint_channels(path.stem) if image == "Clear lacquer roughness" else polymer(path.stem,image)
    packed = png.ljust(aligned(len(png)), b'\0')
    delta = len(packed) - (stop - start)
    for view in doc['bufferViews']:
        offset = view.get('byteOffset', 0)
        if offset >= stop:
            view['byteOffset'] = offset + delta
        elif view is not target and offset + view['byteLength'] > start:
            raise ValueError(f'Overlapping paint data in {path}')
    target['byteLength'] = len(png)
    binary = binary[:start] + packed + binary[stop:]
    doc['buffers'][0]['byteLength'] = len(binary)
    encoded = json.dumps(doc, separators=(',', ':'), ensure_ascii=False).encode('utf-8')
    encoded = encoded.ljust(aligned(len(encoded)), b' ')
    new = (struct.pack('<4sIII4s', magic, version, 28 + len(encoded) + len(binary), len(encoded), kind)
           + encoded + struct.pack('<I4s', len(binary), b'BIN\0') + binary)
    if new != data:
        tmp = path.with_suffix('.glb.tmp')
        tmp.write_bytes(new)
        tmp.replace(path)
        print(path.name)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('vehicles', type=Path, help='Directory of Apex car GLBs to update in place')
    for model in sorted(parser.parse_args().vehicles.glob('*.glb')):
        for name in ('Clear lacquer roughness','Moulded trim grain','Tire grain','Tire sidewall finish'):
            bake(model,name)
