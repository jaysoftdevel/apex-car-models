"""Blender generator for the Gritline Portliner rigid and loaded 20 ft box."""
from pathlib import Path
import sys

import bpy

sys.path.insert(0, str(Path(__file__).resolve().parent))
from build_gritline import block, material, tube
from build_gritline_lorry import build, RIDE
from export_vehicle import export


def cab_and_running_gear(scene):
    build()
    bpy.context.view_layer.update()
    remove = ('Steel ladder chassis', 'Cargo box', 'Cargo perimeter extrusion',
              'Box corner extrusion', 'Pressed sidewall rib', 'Horizontal side impact guard',
              'Cargo door panel', 'Door locking bar', 'Roll-up cargo door hinge',
              'Red rear underride reflector')
    for obj in list(scene.objects):
        if obj.name.startswith(remove):
            bpy.data.objects.remove(obj, do_unlink=True)
            continue
        group = obj.get('relay_group', '')
        if group in ('wheel2', 'wheel3') or obj.name.startswith('Rear mud flap'):
            shift = .65
        elif (group.startswith(('bumper_rear', 'taillamp', 'signal_rear')) or
              obj.get('relay_optic', '').startswith(('tail/', 'reverse/', 'rear_signal/'))):
            shift = 1.06
        else:
            shift = -1.23
        obj.location.y += shift
    for key in list(scene.keys()):
        if key.startswith('relay_pivot_'):
            x, z, station = scene[key]
            scene[key] = (x, z, station + (-.65 if key.endswith(('wheel2', 'wheel3')) else 1.23))


def carrier():
    steel = material('Locking bars', (.47, .51, .54), .32, .76)
    dark = material('Underframe', (.035, .044, .056), .6, .4)
    oxide = material('Tide hull', (.025, .226, .255), .50, .24)
    edge = material('Tide frame', (.012, .126, .145), .53, .32)
    white = material('Tide logotype', (.93, .93, .84), .54)
    gold = material('Twistlock', (.99, .42, .036), .43, .23)
    red = material('Tape', (.83, .052, .024), .38)
    for s in (-1, 1):
        block('Frame rail', 'body', (s*.52, .22, .62), (.15, 8.29, .33), dark)
        block('Auxiliary tank', 'body', (s*.824, -.73, .55), (.51, 1.45, .54), steel, radius=.095)
        for y in (-1.25, -.21):
            block('Tank strap', 'body', (s*.825, y, .55), (.533, .07, .56), dark, radius=.035)
        for z in (.42, .68):
            block('Side underrun rail', 'body', (s*1.126, -.23, z), (.065, 4.12, .101), steel)
        for y in (-2.03, .14, 1.64):
            block('Guard bracket', 'body', (s*1.088, y, .628), (.063, .095, .55), dark)
        for y in (-1.75, 4.13):
            block('Twist lock', 'body', (s*1.125, y, 1.02), (.17, .18, .13), gold)
        for y in range(11):
            block('Conspicuity tape', 'body', (s*1.19, -1.52+y*.544, .916),
                  (.013, .50, .052), red if y % 2 else white, near=True)
    for y in (-1.75, -.5, .82, 2.45, 4.13):
        block('Load cradle', 'body', (0, y, .861), (2.31, .17, .168), dark)
    block('Skeletal trailer bed', 'body', (0, 1.19, .914), (2.37, 6.09, .148), dark)
    block('Container shell', 'body', (0, 1.19, 2.3755), (2.337, 6.028, 2.591), oxide, radius=.021)
    for i in range(23):
        y = -1.55+i*.25
        block('Roof corrugation', 'body', (0, y, 3.674), (2.17, .108, .035), edge, near=True)
    for s in (-1, 1):
        for z in (1.143, 3.606):
            block('Container stringer', 'body', (s*1.17, 1.19, z), (.095, 6.058, .126), edge)
        for y in (-1.756, 4.136):
            block('Corner column', 'body', (s*1.167, y, 2.37), (.10, .166, 2.5), edge)
            for z in (1.142, 3.611):
                block('Corner casting', 'body', (s*1.149, y, z), (.155, .174, .128), steel)
                block('Lift socket', 'body', (s*1.227, y, z), (.009, .083, .05), dark, near=True)
        for i in range(23):
            block('Pressed rib', 'body', (s*1.18, -1.56+i*.25, 2.376), (.068, .119, 2.36),
                  oxide, radius=.024, near=True)
        block('Carrier stripe', 'body', (s*1.216, 1.19, 1.48), (.012, 5.68, .14), gold, radius=0)
        # Read left to right on both outward faces. Raised metal lettering.
        for i, glyph in enumerate(('111010010010010','111010010010111','110101101101110','111100110100111')):
            for n, on in enumerate(glyph):
                if on == '1':
                    block('TIDE', 'body', (s*1.216, 1.19+s*((i-1.5)*.81+(n%3-1)*.201),
                          2.618+(2-n//3)*.204), (.013, .202, .205), white, radius=0)
        block('Sealed door', 'rear_deck', (s*.578, 4.227, 2.372), (1.14, .06, 2.42), edge)
        for z in (1.52, 2.08, 2.64, 3.20):
            block('Door emboss', 'rear_deck', (s*.578, 4.261, z), (1.025, .04, .459), oxide)
            block('Hinge', 'rear_deck', (s*1.07, 4.30, z), (.192, .061, .07), steel, near=True)
        for x in (.184, .862):
            tube('Cam lock', 'rear_deck', [(s*x,4.31,1.18),(s*x,4.31,3.555)], .029, steel)
            block('Latch', 'rear_deck', (s*(x+.094), 4.35, 1.84), (.242, .053, .059), steel)
        block('Door reflector', 'rear_deck', (s*.731, 4.271, 1.21), (.687, .021, .051), red)
    block('Customs placard', 'rear_deck', (-.49,4.29,3.23), (.437,.015,.216), white)
    for i in range(3):
        block('Placard row', 'rear_deck', (-.49,4.303,3.28-i*.051), (.313,.014,.026), dark, near=True)


if __name__ == '__main__':
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.name = 'Gritline Portliner 90'
    scene['relay_ride'] = RIDE
    scene['relay_traffic_export'] = True
    cab_and_running_gear(scene)
    carrier()
    bpy.context.view_layer.update()
    export(Path(sys.argv[sys.argv.index('--')+1]).resolve())
