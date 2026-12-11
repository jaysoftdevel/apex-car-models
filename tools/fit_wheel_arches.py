"""Refit the existing body panels to the calibrated wheel rigs.

Run in background Blender with the unmodified fleet GLBs and an output directory.
Wheel transforms, material assignments, lenses and vertex/index layout are preserved.
"""
import argparse
from dataclasses import dataclass
import json
from pathlib import Path
import struct
import sys

import numpy as np
from mathutils.bvhtree import BVHTree
from scipy.ndimage import gaussian_filter1d, median_filter

sys.path.insert(0, str(Path(__file__).resolve().parent))
from fleet_mesh import EXTERIOR, VehicleFile, wheel_rig

SHELL = EXTERIOR - {"windshield", "window_side_neg", "window_side_pos", "window_rear", "window_roof"}
ANGLES = np.deg2rad(np.arange(-81, 82, 4.5))


def smooth(lo, hi, value):
    t = np.clip((value - lo) / (hi - lo), 0., 1.)
    return t * t * (3. - 2. * t)


def surface(parts, materials):
    triangles = [part.triangles[:, :, :3] for part in parts
                 if part.group in SHELL and materials[part.material]["name"] != "Undertray"]
    points, indices = np.unique(np.concatenate(triangles).reshape(-1, 3), axis=0, return_inverse=True)
    return BVHTree.FromPolygons(points.tolist(), indices.reshape(-1, 3).tolist(), all_triangles=True)


@dataclass
class Arch:
    center: np.ndarray
    side: int
    width: float
    tire: float
    curve: np.ndarray
    skin: np.ndarray
    offset: np.ndarray
    lining: float = 0.

    def deform(self, points):
        radial = points[:, 1:3] - self.center[1:3]
        radius = np.linalg.norm(radial, axis=1)
        theta = np.arctan2(radial[:, 1], radial[:, 0])
        distance = radius - np.interp(theta, ANGLES, self.curve)
        depth = points[:, 0] * self.side - np.interp(theta, ANGLES, self.skin)
        amount = np.interp(theta, ANGLES, self.offset)
        # Both sides of the lip use the same deformation at shared positions.
        # Its weight falls off before the hood, cabin and lower sill.
        reach = np.where(amount > 0., -.168, -.120)
        weight = smooth(reach, -.028, depth) * smooth(-.175, -.012, distance)
        weight *= 1. - smooth(.012, .245, distance)
        weight *= 1. - smooth(np.deg2rad(63.), np.deg2rad(95.), np.abs(theta))
        movement = weight * amount
        if self.lining:
            side = (points[:, 0] - self.center[0]) * self.side
            deep = self.lining > .070
            side_blend = smooth(-self.width - .09, -self.width - .01, side) if deep else smooth(-.050, .038, side)
            outer = side_blend * (1. - smooth(self.width + .018, self.width + .065, side))
            crown = 1. - smooth(np.deg2rad(81.), np.deg2rad(112.), np.abs(theta))
            relief = self.tire + self.lining * (.78 + .22 * np.cos(theta)) - radius
            # Open up the return flanges inside the outer lip. The smoothed
            # positive part leaves useful thickness in the lining as it moves.
            expansion = .48 * (np.sqrt(relief * relief + .016 ** 2) + relief)
            movement += outer * crown * np.minimum(expansion, .320) * smooth(.018, .095, radius)
        result = points.copy()
        result[:, 1:3] += radial * (movement / np.maximum(radius, .001))[:, None]
        return result


def outline(tree, center, width, tire, side):
    shoulder = abs(float(center[0])) + width
    radial = np.arange(tire - .120, tire + .290, .004)
    lips = []
    skin = []

    for theta in ANGLES:
        unit = np.array((np.cos(theta), np.sin(theta)))
        depths = []
        for y, z in center[1:3] + radial[:, None] * unit:
            point, _, _, _ = tree.ray_cast((side * (shoulder + .50), y, z), (-side, 0., 0.), .68)
            depths.append(np.nan if point is None else side * point.x)
        depths = np.array(depths)
        outside = depths[(radial > tire + .055) & np.isfinite(depths)]
        # Ignore interior liners and sparsely scattered faces behind the outer fender.
        reference = np.quantile(outside, .72) if outside.size else shoulder - .090
        valid = depths >= max(shoulder - .145, reference - .080)
        contiguous = np.flatnonzero(valid[:-2] & valid[1:-1] & valid[2:])
        if not len(contiguous):
            lips.append(np.nan)
            skin.append(reference)
            continue
        start = contiguous[0]
        lips.append(radial[start])
        outer_roll = depths[start:start + 15]
        skin.append(np.quantile(outer_roll[np.isfinite(outer_roll)], .76))

    indices = np.flatnonzero(np.isfinite(lips))
    if len(indices) < 6:
        raise ValueError(f"No continuous wheel arch at {center.tolist()}")
    lips = np.interp(np.arange(len(ANGLES)), indices, np.asarray(lips)[indices])
    return gaussian_filter1d(median_filter(lips, size=5), 1.35), gaussian_filter1d(median_filter(skin, size=5), 1.50)


def requested_offset(curve, skin, hub, width, tire, front):
    # A lower outer lip needs extra vertical room as a steered tire swings
    # towards it. A lip past the tire shoulder can sit closer to the wheel.
    reach = np.maximum(0., abs(hub[0]) + width - skin)
    above_hub = np.cos(ANGLES)
    corner = np.abs(np.sin(ANGLES))
    static_gap = np.clip(.109 * tire, .035, .047)
    if front:
        static_gap += .009 * corner
    compression = (.043 if front else .038) * above_hub
    tuck = smooth(.003, .072, reach)
    desired = tire + static_gap + tuck * compression
    # Keep factory proportions at the bottom of the arch, where the outline
    # meets the rocker and bumpers, and retain the original crown shape.
    offset = gaussian_filter1d(np.clip(desired - curve, -.085, .092), 1.25)
    return np.where(np.abs(offset) < .005, 0., offset)


def arches_for(tree, wheels):
    arches = []
    for corner, (center, width, tire) in sorted(wheels.items()):
        side = 1 if corner % 2 else -1
        curve, skin = outline(tree, center, width, tire, side)
        offset = requested_offset(curve, skin, center, width, tire, corner < 2)
        arches.append(Arch(center, side, width, tire, curve, skin, offset))
    return arches


def transform(points, arches):
    warped = points
    for arch in arches:
        limit = -arch.width - .09 if arch.lining > .070 else arch.width - .20
        reachable = ((warped[:, 0] - arch.center[0]) * arch.side > limit)
        reachable &= np.abs(warped[:, 2] - arch.center[2]) < arch.tire + .56
        reachable &= np.abs(warped[:, 1] - arch.center[1]) < arch.tire + .56
        if reachable.any():
            if warped is points:
                warped = points.copy()
            warped[reachable] = arch.deform(warped[reachable])
    return warped


def refit_primitive(source, attributes, arches):
    points = source.accessor(attributes["POSITION"])
    warped = transform(points, arches)
    changed = np.any(np.abs(warped - points) > 1.e-7, axis=1)
    if not changed.any():
        return 0
    normals = source.accessor(attributes["NORMAL"])
    # Carry the original polished-surface normals through the same smooth map.
    # This retains the weighted shading and seam normals from the authoring bake.
    step = np.eye(3, dtype=np.float32) * .00035
    here = points[changed]
    jacobian_transpose = np.stack([(transform(here + delta, arches) -
                                    transform(here - delta, arches)) / .00070 for delta in step], axis=1)
    adjusted = np.linalg.solve(jacobian_transpose, normals[changed, :, None])[:, :, 0]
    adjusted /= np.maximum(np.linalg.norm(adjusted, axis=1)[:, None], 1.e-8)
    normals[changed] = adjusted
    points[:] = warped
    accessor = source.document["accessors"][attributes["POSITION"]]
    accessor["min"] = points.min(axis=0).tolist()
    accessor["max"] = points.max(axis=0).tolist()
    return int(changed.sum())


def fit_model(model, output, report_only):
    source = VehicleFile(model)
    parts = list(source.parts(0))
    wheels = wheel_rig(parts, source.materials)
    arches = arches_for(surface(parts, source.materials), wheels)
    if not report_only:
        source.binary = memoryview(bytearray(source.binary))
        changes = [0, 0, 0]
        fits = arches
        # A few imported inner return flanges extend into the moved tread
        # despite having a presentable outer lip. Fit those reliefs separately.
        reliefs = {
            "caldera-r": {0: .051, 2: .052, 3: .052},
            "cipher-gt": {2: .102, 3: .102},
            "emberline-s": {0: .049, 1: .049, 2: .047, 3: .047},
            "ironwood-57": {2: .043, 3: .043},
            "velora-gt": {0: .049, 1: .049, 2: .075, 3: .075},
            "quarry-rs": {0: .044, 1: .044, 2: .046, 3: .046},
        }.get(model.stem, {})
        for arch in fits:
            if np.ptp(arch.curve) > .18 and model.stem == "cipher-gt":
                # The separate liner and body have alternating hits in this profile.
                arch.offset = np.zeros_like(arch.offset)
        for stage in range(3):
            for node in source.document["nodes"]:
                level, _, group = node["name"].partition("/")
                if level not in {"LOD0", "LOD1", "LOD2"} or group not in SHELL:
                    continue
                for primitive in source.document["meshes"][node["mesh"]]["primitives"]:
                    changes[int(level[-1])] += refit_primitive(source, primitive["attributes"], fits)
            if stage == 0:
                fits = arches_for(surface(list(source.parts(0)), source.materials), wheels)
                for arch in fits:
                    arch.offset = np.clip(arch.offset * .57, -.025, .052)
                    if np.ptp(arch.curve) > .18 and model.stem == "cipher-gt":
                        arch.offset.fill(0.)
            elif stage == 1:
                for index, arch in enumerate(fits):
                    arch.offset.fill(0.)
                    arch.lining = reliefs.get(index, 0.)
                fits = [arch for arch in fits if arch.lining]
        tree = surface(list(source.parts(0)), source.materials)
        encoded = json.dumps(source.document, separators=(",", ":"), ensure_ascii=False).encode()
        encoded += b" " * (-len(encoded) % 4)
        with (output / model.name).open("wb") as target:
            target.write(struct.pack("<4sIII4s", b"glTF", 2, 28 + len(encoded) + len(source.binary),
                                     len(encoded), b"JSON"))
            target.write(encoded)
            target.write(struct.pack("<I4s", len(source.binary), b"BIN\0"))
            target.write(source.binary)
        print(f"{model.stem}, moved vertices per LOD {changes}", flush=True)
    else:
        print(model.stem, flush=True)
    crown = np.abs(ANGLES) <= np.deg2rad(54.)
    for index, arch in enumerate(arches):
        before = (arch.curve[crown] - arch.tire) * 1000.
        offset = arch.offset[crown] * 1000.
        after = before
        if not report_only:
            curve, _ = outline(tree, arch.center, arch.width, arch.tire, arch.side)
            after = (curve[crown] - arch.tire) * 1000.
        print(f"  {index} crown gap mm {before.min():.0f}/{np.median(before):.0f}/{before.max():.0f}"
              f" -> {after.min():.0f}/{np.median(after):.0f}/{after.max():.0f},"
              f" applied {offset.min():.0f} to {offset.max():.0f} mm", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("vehicles", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--model")
    parser.add_argument("--measure", action="store_true")
    args = parser.parse_args(sys.argv[sys.argv.index("--") + 1:])
    models = sorted(args.vehicles.glob(f"{args.model or '*'}.glb"))
    if not models or args.vehicles.resolve() == args.output.resolve():
        parser.error("Provide a fleet and a separate output directory")
    args.output.mkdir(parents=True, exist_ok=True)
    for model in models:
        fit_model(model, args.output, args.measure)


if __name__ == "__main__":
    main()
