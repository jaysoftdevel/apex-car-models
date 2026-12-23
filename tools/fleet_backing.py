"""Back structural openings with recessed bodywork on the calibrated fleet."""

import numpy as np

from fleet_mesh import wheel_rig


# Projection checks show missing backing in these authored parts. Openings
# around spoilers and brake rotors remain outside the scope of the liners.
TRAY_CARS = {"argent-x10", "meridian-r6", "aster-gts", "lumen-s4", "camaro-v8"}
WHEEL_CARS = {"argent-x10", "vesper-r", "aster-gts", "lumen-s4", "camaro-v8", "solstice-gt", "solstice-r"}
HOOD_CARS = {"daybreak-20"}
RADIATOR_CARS = {"meridian-r6"}


def face_up(triangles, axis, sign):
    cross = np.cross(triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0])
    turn = cross[:, axis] * sign < 0.
    triangles[turn] = triangles[turn][:, (0, 2, 1)]
    return triangles


def wheelhouse(center, half_width, radius, front, level):
    # The inboard bulkhead is past the furthest edge of a steered tire, even
    # at full suspension travel. Leave the brake and wheel opening in front.
    steer = .78 if front else .12
    sweep = half_width * np.cos(steer) + radius * np.sin(steer)
    side = np.sign(center[0])
    x = center[0] - side * (sweep + .049)
    angles = np.linspace(-.12, np.pi + .12, (20, 12, 8)[level])
    y_base = center[1] - radius * .17
    outline = np.column_stack((np.full(len(angles), x),
                               center[1] + (radius + .115) * np.sin(angles),
                               center[2] + (radius + .135) * np.cos(angles)))
    foot = outline[(0, -1), :].copy()
    foot[:, 1] = y_base
    outline = np.vstack((foot[0], outline, foot[1]))
    middle = np.repeat(outline.mean(axis=0)[None, :], len(outline), axis=0)
    return face_up(np.stack((middle, outline, np.roll(outline, -1, axis=0)), axis=1), 0, side)


def tray(parts, wheels):
    shell = np.concatenate([p.triangles[:, :, :3].reshape(-1, 3) for p in parts
                            if p.group in {"body", "bumper_front", "bumper_rear", "skirt_neg", "skirt_pos"}])
    limits = np.quantile(shell[:, 2], (.02, .98))
    back, front = np.mean([wheels[2][0][2], wheels[3][0][2]]), np.mean([wheels[0][0][2], wheels[1][0][2]])
    rows = (limits[0] + .23, back - .24, back + .30, front - .33, front + .26, limits[1] - .21)
    width = min(abs(center[0]) - half_width for center, half_width, _ in wheels.values()) - .225
    width = max(.26, width)
    strips = []
    for i, z in enumerate(rows):
        nearby = shell[np.abs(shell[:, 2] - z) < .36]
        lower = float(np.quantile(nearby[:, 1], .1)) if len(nearby) else float(np.quantile(shell[:, 1], .1))
        top = min(lower + .034, -.13)
        span = width * (.72 if i in (0, len(rows) - 1) else 1.)
        strips.append([[x, top + .025 * abs(x) / span, z] for x in (-span, 0., span)])
    pairs = np.asarray(strips)
    # One curved ribbed undertray, with shallow tapered ends inside the bumpers.
    a, b = pairs[:-1, :-1], pairs[:-1, 1:]
    c, d = pairs[1:, :-1], pairs[1:, 1:]
    faces = np.stack((a, b, d, a, d, c), axis=2).reshape(-1, 3, 3)
    return face_up(faces, 1, -1.)


def hood_liner(parts, wheels):
    # Return flange beneath the hood remains recessed when the edges separate.
    # Copy only the exterior hood patch so no liner reaches the cabin.
    skin = np.concatenate([p.triangles[:, :, :3] for p in parts if p.group == "hood_trim"])
    vertical = np.cross(skin[:, 1] - skin[:, 0], skin[:, 2] - skin[:, 0])[:, 1]
    surface = skin[vertical > 1.e-6].copy()
    center = (surface.min(axis=(0, 1)) + surface.max(axis=(0, 1))) * .5
    surface[:, :, 0] = center[0] + (surface[:, :, 0] - center[0]) * 1.13
    surface[:, :, 1] -= .046
    length = surface[:, :, 2] - center[2]
    surface[:, :, 2] = center[2] + length * np.where(length < 0., 1.24, 1.12)
    keep = np.ones(len(surface), dtype=bool)
    for i in range(2):
        center, half_width, radius = wheels[i]
        side = np.sign(center[0])
        lock = .86
        sweep = half_width * np.cos(lock) + radius * np.sin(lock)
        radial = np.hypot(half_width, radius)
        # Check whole faces against the tire at full bump and rack lock.
        lateral = np.max(surface[:, :, 0] * side, axis=1) >= abs(center[0]) - sweep - .012
        longitude = (surface[:, :, 2].max(axis=1) >= center[2] - radial - .012) & \
                    (surface[:, :, 2].min(axis=1) <= center[2] + radial + .012)
        low = surface[:, :, 1].min(axis=1) <= center[1] + radius + .147
        keep &= ~(lateral & longitude & low)
    return surface[keep]


def radiator(parts):
    # The slats stay distinct. Add the shadowed heat-exchanger face in the
    # duct rather than capping the grille at the visible front bumper.
    bumper = np.concatenate([p.triangles[:, :, :3].reshape(-1, 3) for p in parts
                             if p.group == "bumper_front"])
    width = np.quantile(np.abs(bumper[:, 0]), .95) * .35
    z = bumper[:, 2].max() - .22
    below = bumper[:, 1].min() + .036
    top = below + .24
    points = np.array([[-width, below, z], [width, below, z], [width, top, z], [-width, top, z]])
    return points[((0, 1, 2), (0, 2, 3)), :]


def backing_parts(source, name, level):
    parts = list(source.parts(level))
    if name in WHEEL_CARS | TRAY_CARS | HOOD_CARS:
        wheels = wheel_rig(parts, source.materials)
    if name in WHEEL_CARS:
        for corner, (center, width, radius) in wheels.items():
            yield wheelhouse(center, width, radius, corner < 2, level)
    if name in TRAY_CARS:
        yield tray(parts, wheels)
    if name in HOOD_CARS:
        yield hood_liner(parts, wheels)
    if name in RADIATOR_CARS:
        yield radiator(parts)


def cover_geometry(source, writer, name):
    if name not in TRAY_CARS | WHEEL_CARS | HOOD_CARS | RADIATOR_CARS:
        return 0
    materials = writer.document["materials"]
    liner = len(materials)
    materials.append({"name": "Recessed chassis liner", "alphaMode": "OPAQUE",
                      "pbrMetallicRoughness": {"baseColorFactor": [.023, .025, .028, 1.],
                                               "roughnessFactor": .76, "metallicFactor": .05}})
    count = 0
    for level in range(3):
        triangles = np.concatenate(list(backing_parts(source, name, level)))
        cross = np.cross(triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0])
        length = np.linalg.norm(cross, axis=1)
        valid = length > 1.e-9
        vertices = triangles[valid].reshape(-1, 3)
        normals = np.repeat(cross[valid] / length[valid, None], 3, axis=0)
        # The dark molded liner is untextured but retains sane coordinates for
        # preview tools and later chassis material work.
        uv = vertices[:, (2, 1)].copy() * 2.
        primitive = {"attributes": {"POSITION": writer.accessor(vertices, 3, 5126, bounds=True),
                                     "NORMAL": writer.accessor(normals, 3, 5126),
                                     "TEXCOORD_0": writer.accessor(uv, 2, 5126)},
                     "indices": writer.accessor(np.arange(len(vertices)), 1, 5123), "material": liner}
        writer.mesh(f"LOD{level}/chassis_liner", [primitive])
        count += np.count_nonzero(valid)
    return count
