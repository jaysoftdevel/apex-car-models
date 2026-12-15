"""Fair the Gritline's shorter, more raked cabin into the original beltline."""

import bpy
from mathutils import Vector


BELT_HEIGHT = .799
FRONT_SEAT_ANGLE = -.166
REAR_SEAT_ANGLE = -.11
PEDAL_X = (.490, .374, .260)


def canopy(x, y, z):
    # A gentle departure at the belt keeps all glazing, seams and seals on
    # the same surface while bringing the roof down and both headers inboard.
    t = min(1., max(0., (z-BELT_HEIGHT)/.632))
    blend = t*t
    return (x*(1.-.014*blend), y+(.020-.088*(y-.350))*blend, z-.108*blend)


def resize_cabin(scene):
    bpy.context.view_layer.update()
    for obj in scene.objects:
        if obj.type != 'MESH':
            continue
        world = obj.matrix_world
        local = world.inverted()
        for vertex in obj.data.vertices:
            point = world @ vertex.co
            if point.z > BELT_HEIGHT:
                vertex.co = local @ Vector(canopy(*point))
        obj.data.update()
    for key in tuple(scene.keys()):
        if key.startswith('relay_pivot_'):
            x, z, station = scene[key]
            x, y, z = canopy(x, -station, z)
            scene[key] = (x, z, -y)
