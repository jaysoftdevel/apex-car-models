"""Fit rounded bumper covers to the editable Daybreak 20 and bake its game LODs.

Run with Blender in background mode. Pass the original .blend, the revised
.blend, and the runtime .glb after --.
"""
from pathlib import Path
import math
import sys

import bmesh
import bpy
from mathutils import Vector

sys.path.insert(0, str(Path(__file__).resolve().parent))
import export_vehicle
from refine_fleet_source import add_mesh, uv_patch
from repack_authoring import load_clean_scene, save_clean_scene


def ring_xy(theta, half_width, bottom, top, exponent):
    x, z = math.cos(theta), math.sin(theta)
    scale = (abs(x)**exponent + abs(z)**exponent)**(-1. / exponent)
    return Vector((half_width*x*scale, (top+bottom)*.5+(top-bottom)*.5*z*scale))


def section_profile(panels, direction, station, center):
    # Get the vertices of the real cut through the fenders, deck and undertray.
    # Chrome interiors can also cross this plane, so use only the exterior seams.
    points = {}
    origin = Vector((0., center))
    for panel in panels:
        finishes = ('Coated trim','Chrome') if panel.get('relay_fender_return') else ('Paint','Undertray')
        model = bmesh.new()
        model.from_mesh(panel.data)
        for edge in model.edges:
            if not edge.is_boundary:
                continue
            if any(abs(v.co.y-direction*station) > .001 for v in edge.verts):
                continue
            material = panel.data.materials[edge.link_faces[0].material_index]
            if not material.name.startswith(finishes):
                continue
            for vert in edge.verts:
                x, _, z = vert.co
                angle = math.atan2((z-center)/.41, x/.78)
                key = round(angle, 5)
                point = Vector((x, z))
                if key not in points or (point-origin).length > (points[key]-origin).length:
                    points[key] = point
        model.free()

    if len(points) < 16:
        raise ValueError("Daybreak bumper seam is incomplete")
    section = sorted(points.items())
    # Add samples along long source edges while retaining every original joint.
    samples = []
    for index, (theta, start) in enumerate(section):
        end_angle, end = section[(index+1) % len(section)]
        if end_angle <= theta:
            end_angle += math.tau
        pieces = max(1, math.ceil((end_angle-theta)/.065))
        samples.extend((theta+(end_angle-theta)*i/pieces, start.lerp(end, i/pieces))
                       for i in range(pieces))
    return samples


def loft(name, group, material, rings, front, cap=False):
    points = [tuple(point) for ring in rings for point in ring]
    width = len(rings[0])
    faces = []
    for row in range(len(rings)-1):
        for i in range(width):
            j = (i+1) % width
            face = (row*width+i, row*width+j, (row+1)*width+j, (row+1)*width+i)
            faces.append(face if front else face[::-1])
    if cap:
        final = tuple(range(len(points)-width, len(points)))
        faces.append(final if front else final[::-1])
    return add_mesh(name, group, material, points, faces, smooth=True)


def elliptical_panel(name, group, material, surface, center, size, offset, front, tilt=0.):
    def point(theta, radius, depth):
        shape = ring_xy(theta, size[0], -size[1], size[1], 3.8)*radius
        return surface(center[0]+shape.x, center[1]+shape.y+tilt*shape.x, depth)

    angles = [math.tau*i/32 for i in range(32)]
    base = [point(theta, 1., offset-.005) for theta in angles]
    face = [point(theta, .92, offset) for theta in angles]
    loft(name, group, material, [base, face], front, cap=True)


def sculpt_bumper(name, group, panels, front, materials):
    direction = -1 if front else 1
    station = 4.46*.412
    outer = (.695,.243,.685) if front else (.700,.279,.837)
    intake = (.473,.316,.514) if front else (.428,.352,.501)
    center = (outer[1]+outer[2])*.5
    profile = section_profile(panels, direction, station, center)
    paint, trim = materials['Paint'], materials['Coated trim']

    def face(x, z, offset=0.):
        # The crown stands proud in the middle and rolls back towards the corners.
        setback = .145*(x/.78)**2+.048*((z-center)/.30)**2
        return Vector((x, direction*((2.227 if front else 2.221)-setback+offset), z))

    shoulder = [ring_xy(theta, *outer, 4.2) for theta, _ in profile]
    mouth = [ring_xy(theta, *intake, 4.6) for theta, _ in profile]
    control = []
    for (_, joint), outside, inside in zip(profile, shoulder, mouth):
        start = Vector((joint.x, direction*(station-.0015), joint.y))
        tangent = Vector((joint.x, direction*(station+.13), joint.y))
        end = face(*outside)
        extended = outside+(outside-inside)*.23
        # The end tangent lies on the fascia, giving paint reflections a smooth path.
        handle = end+(face(*extended)-end)
        control.append((start, tangent, handle, end))

    def bezier(points, t):
        a,b,c,d = points
        u = 1.-t
        return a*u**3+b*3.*u*u*t+c*3.*u*t*t+d*t**3

    rings = [[bezier(points, i/13) for points in control] for i in range(14)]
    rings.extend([face(*a.lerp(b, row/8)) for a,b in zip(shoulder,mouth)] for row in range(1,9))
    # A sampled quarter-circle forms the painted roll around the opening.
    radial = [(b-a).normalized() for a,b in zip(shoulder,mouth)]
    for i in range(1,6):
        angle = math.pi*.5*i/5
        rings.append([face(*(point+heading*(.013*math.sin(angle))), -.013*(1.-math.cos(angle)))
                      for point, heading in zip(mouth, radial)])
    loft(name+' continuous cover', group, paint, rings, front)
    throat = [point+heading*.013 for point,heading in zip(mouth,radial)]
    inner = [face(*point,-.062) for point in throat]
    loft(name+' recessed opening', group, trim,
         [rings[-1], inner], front)
    grille = materials['Grille inlet' if front else 'Grille']
    intake_center = Vector((0.,(intake[1]+intake[2])*.5))
    inner_support = [face(*point.lerp(intake_center,.65),-.062) for point in throat]
    loft(name+' recessed backing', group, grille, [inner,inner_support], front, cap=True)
    for row in range(6):
        z = intake[1]+.027+row*(intake[2]-intake[1]-.054)/5
        edge = intake[0]*(1.-abs((z-(intake[1]+intake[2])*.5)/((intake[2]-intake[1])*.5))**4.6)**(1./4.6)-.024
        uv_patch(name+' rounded louvre', group, trim,
                 lambda u,v: face((2.*u-1.)*edge, z+(v-.5)*.011, -.038+.006*math.sin(v*math.pi)),
                 22,4,reverse=not front)

    for side, label in ((-1,'neg'),(1,'pos')):
        lamp = ('headlamp_' if front else 'taillamp_')+label
        z = .571 if front else .665
        tilt = side*(.19 if front else .12)
        elliptical_panel(name+' light housing',lamp,trim,face,
                         (side*.502,z),(.146,.042 if front else .037),.005,front,tilt)
        if front:
            elliptical_panel('Recessed projector',lamp,materials['Head reflector'],face,
                             (side*.544,z-.011),(.060,.014),.012,front,tilt)
            elliptical_panel('Daytime light guide',lamp,materials['Daytime ring'],face,
                             (side*.502,z+.019),(.123,.008),.013,front,tilt)
        else:
            elliptical_panel('Tail light guide',lamp,materials['Tail lens'],face,
                             (side*.502,z+.008),(.128,.016),.012,front,tilt)
            elliptical_panel('Reversing light guide',lamp,materials['Reverse lens'],face,
                             (side*.495,z-.020),(.045,.009),.012,front,tilt)
            elliptical_panel('Lower rear reflector',lamp,materials['Tail lens'],face,
                             (side*.530,.417),(.056,.010),.006,front,tilt)
    if not front:
        elliptical_panel('Blank plate mount',group,trim,face,(0.,.572),(.166,.036),.006,front)
        for side in (-1,1):
            elliptical_panel('Tailpipe shroud',group,materials['Chrome'],face,
                             (side*.555,.339),(.086,.033),.009,front)
            elliptical_panel('Tailpipe inset',group,grille,face,(side*.555,.339),(.070,.023),.013,front)


def refine(scene):
    if scene.get('model') != 'daybreak-20':
        raise ValueError("Expected the editable Daybreak 20")
    panels = [obj for obj in scene.objects if obj.get('relay_group') in ('body','hood_trim','rear_deck')]
    materials = {m.name.removesuffix('.001'):m for m in bpy.data.materials}
    for obj in list(scene.objects):
        group = obj.get('relay_group','')
        if obj.name in ('bumper_front-001','bumper_rear-002') or obj.get('relay_fender_return'):
            # The lower fender returns lie inboard of the cut and complete the wheel arches.
            obj['relay_fender_return'] = True
            panels.append(obj)
        elif group in ('bumper_front','bumper_rear') or group.startswith(('headlamp_','taillamp_')):
            bpy.data.objects.remove(obj, do_unlink=True)
    sculpt_bumper('Front bumper','bumper_front',panels,True,materials)
    sculpt_bumper('Rear bumper','bumper_rear',panels,False,materials)
    bpy.ops.outliner.orphans_purge(do_local_ids=True,do_linked_ids=True,do_recursive=True)


if __name__ == '__main__':
    source, output, runtime = (Path(arg).resolve() for arg in sys.argv[sys.argv.index('--') + 1:])
    scene = load_clean_scene(source)
    refine(scene)
    save_clean_scene(output, scene)
    export_vehicle.export(runtime)
