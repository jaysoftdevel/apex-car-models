"""Fit the Gritline's interior hardware to the original cabin dimensions."""

from math import cos, pi, sin, tan, tau

import bpy
from mathutils import Vector
import numpy as np

from build_gritline_proportions import PEDAL_X, REAR_SEAT_ANGLE


_DIALS = (
    ('speedometer', .442, 220, 11, 'KM/H'),
    ('tachometer', .305, 8, 8, 'RPM X1000'),
)
_DIAL_HEIGHT = .925

_GLYPHS = {
    '0': ('111', '101', '101', '101', '111'),
    '1': ('010', '110', '010', '010', '111'),
    '2': ('111', '001', '111', '100', '111'),
    '3': ('111', '001', '111', '001', '111'),
    '4': ('101', '101', '111', '001', '001'),
    '5': ('111', '100', '111', '001', '111'),
    '6': ('111', '100', '111', '101', '111'),
    '7': ('111', '001', '010', '100', '100'),
    '8': ('111', '101', '111', '101', '111'),
    '9': ('111', '101', '111', '001', '111'),
    'C': ('111', '100', '100', '100', '111'),
    'F': ('111', '100', '110', '100', '100'),
    'H': ('101', '101', '111', '101', '101'),
    'K': ('101', '101', '110', '101', '101'),
    'M': ('101', '111', '101', '101', '101'),
    'P': ('111', '101', '111', '100', '100'),
    'R': ('110', '101', '110', '101', '101'),
    'X': ('101', '101', '010', '101', '101'),
    '/': ('001', '001', '010', '100', '100'),
    '.': ('000', '000', '000', '000', '010'),
    ' ': ('000', '000', '000', '000', '000'),
}


def _dial_angle(fraction):
    # Match the chassis-space needle's clockwise 270-degree sweep in VehicleArt.
    return tau * (.625 - .75 * fraction)


def _print_label(atlas, label, left, top, color):
    for index, character in enumerate(label):
        x = left + index * 4
        mask = np.array([[pixel == '1' for pixel in row] for row in _GLYPHS[character]])
        atlas[top:top+5, x:x+3][mask] = color


def _instrument_prints(api, folder):
    """Keep the dials, LCD and perforations in a single small material batch."""
    atlas = np.full((128, 256, 3), (30, 31, 30), dtype=np.uint8)
    dark_ink, dial_ink = (97, 99, 85), (187, 184, 159)
    for dial, (_, _, limit, steps, unit) in enumerate(_DIALS):
        tile = 64 * dial
        indices = (*range(0, steps-1, 2), steps) if dial == 0 else range(steps+1)
        for i in indices:
            angle = _dial_angle(i / steps)
            label = str(i * limit // steps)
            _print_label(atlas, label,
                         int(tile + 32 + 20 * cos(angle) - 2 * len(label)),
                         int(30 - 20 * sin(angle)), dial_ink)
        _print_label(atlas, unit, tile + 32 - 2 * len(unit), 33, dark_ink)
    atlas[44:52, 16:48] = (51, 52, 46)
    _print_label(atlas, '142160', 20, 45, dial_ink)
    atlas[6:28, 132:220] = (127, 149, 101)
    for row in range(7, 28, 3):
        atlas[row, 132:220] = (121, 142, 94)
    _print_label(atlas, 'FM 98.6', 162, 14, (39, 62, 33))
    for row in range(69, 125, 3):
        shift = (row // 3) % 2
        atlas[row:row+2, 4+shift:61:3] = (11, 12, 12)
        atlas[row+2, 4+shift:61:3] = (49, 50, 48)
    control = api.material('Cabin instrument printing', (1., 1., 1.), .76)
    api.texture(control, folder, 'Gritline instrument faces and grilles', atlas)
    return control


def _atlas_face(api, name, print_material, center, axis_u, axis_v, bounds, *, segments=0, near=True):
    left, top, right, bottom = bounds
    c, u, v = map(Vector, (center, axis_u, axis_v))
    perimeter = ([(cos(tau * i / segments), sin(tau * i / segments)) for i in range(segments)]
                 if segments else [(-1., -1.), (1., -1.), (1., 1.), (-1., 1.)])
    vertices = [c + x * u + y * v for x, y in perimeter]
    uv = [((left + (right-left) * (.5+.5*x)) / 256, 1. - (bottom + (top-bottom) * (.5+.5*y)) / 128)
          for x, y in perimeter]
    detail = api.surface(name, 'cabin', vertices, [tuple(range(len(vertices)))], print_material, uv=uv, near=near)
    detail['relay_lods'] = (1., 1., 1.)
    return detail


def _retaining_belts(api, m, side):
    a = side
    path = [(a*.664, .396, 1.172), (a*.666, .393, 1.148), (a*.676, .383, 1.108),
            (a*.697, .352, .738), (a*.690, .344, .591), (a*.668, .355, .474)]
    positions = list(map(Vector, path))
    inward = Vector((-a, 0, 0))
    vertices, uv = [], []
    length = 0.
    for i, point in enumerate(positions):
        prev, nxt = max(0, i-1), min(len(positions)-1, i+1)
        strap_across = (positions[nxt] - positions[prev]).cross(inward).normalized() * .023
        if i:
            length += (point-positions[i-1]).length
        vertices.extend((point-strap_across-inward*.0009, point+strap_across-inward*.0009,
                         point+strap_across+inward*.0009, point-strap_across+inward*.0009))
        uv.extend(((0.,length*8), (1.,length*8), (1.,length*8), (0.,length*8)))
    faces = [(4*i+k, 4*i+(k+1)%4, 4*(i+1)+(k+1)%4, 4*(i+1)+k)
             for i in range(len(path)-1) for k in range(4)]
    faces.extend(((3, 2, 1, 0), tuple(range(len(vertices)-4, len(vertices)))))
    ribbon = api.surface('Flat inertia-reel webbing', 'cabin', vertices, [face[::-1] for face in faces],
                         m['belt'], uv=uv)
    ribbon['relay_lods'] = (1., 1., 1.)
    api.block('Rounded pillar belt guide', 'cabin', (a*.666,.393,1.173), (.041,.078,.050), m['trim'],
              radius=.011, near=True)
    api.block('Belt tongue', 'cabin', (a*.679,.375,.891), (.014,.044,.055), m['exhaust'],
              radius=.006, near=True)
    api.block('Belt reel sill cover', 'cabin', (a*.680,.365,.494), (.048,.114,.098), m['trim'], radius=.013)
    api.block('Seat belt buckle sleeve', 'cabin', (a*.161,.195,.481), (.059,.108,.073), m['gasket'],
              radius=.012, near=True)


def _door_cards(api, m, print_material, side):
    a = side
    # Taper the upholstery toward the latch and leave clearance for the manual crank.
    def fabric(u, v):
        width = .30 + .70 * sin(.07 * tau + .43 * tau * u)
        y = -.298 + .780 * u
        z = .709 + (.5-v) * .095 * width
        return (a*(.654 - .010 * sin(tau*u/2) * sin(tau*v/2)), y, z)

    api.patch('Tapered cloth door card insert', 'cabin', fabric, 12, 5, m['cloth'], reverse=a < 0,
              repeat=(7, 2))
    api.block('Inset door latch surround', 'cabin', (a*.640,-.191,.733), (.042,.140,.045), m['trim'],
              radius=.011, near=True)
    api.block('Interior door release lever', 'cabin', (a*.618,-.197,.737), (.009,.094,.015), m['exhaust'],
              radius=.004, near=True)
    speaker = (a*.650,-.501,.512)
    api.ring('Front door speaker flange', 'cabin', speaker,
             [(0.,.079), (-a*.007,.078), (-a*.013,.072), (-a*.012,.065)],
             m['gasket'], segments=24)
    _atlas_face(api, 'Perforated door speaker face', print_material, (a*.641,-.501,.512),
                (0.,-a*.067,0.), (0.,0.,.067), (5,70,59,123), segments=24)
    api.block('Seat slide track', 'cabin', (a*.536,.175,.427), (.030,.502,.044), m['exhaust'],
              radius=.006, near=True)
    api.tube('Seat release bar', 'cabin', [(a*.539,-.052,.458),(a*.530,-.132,.448),
            (a*.438,-.153,.459),(a*.339,-.152,.472)], .008, m['under'], near=True)


def _dashboard(api, m, print_material):
    api.block('Instrument pod behind the face plates', 'cabin', (.3735,-.553,_DIAL_HEIGHT),
              (.324,.054,.100), m['gasket'], radius=.024)
    brow = api.patch('Curved instrument glare hood', 'cabin', lambda u,v:(
        .3735+.226*cos(pi*u), -.505-.247*v, .861+(.125-.039*v)*sin(pi*u)**.70),
        24, 11, m['dash'])
    hood = brow.modifiers.new('Molded glare hood wall', 'SOLIDIFY')
    hood.thickness = .007
    pigment = api.material('Analog needle pigment', (.46,.071,.034), .66)
    for i, (group, x, _, steps, _) in enumerate(_DIALS):
        _atlas_face(api, 'Printed analog instrument face', print_material, (x,-.520,_DIAL_HEIGHT),
                    (-.042,0.,0.), (0.,0.,.042), (64*i+1, 1,64*i+63,63), segments=28)
        api.ring('Stamped analog instrument bezel', 'cabin', (x,-.522,_DIAL_HEIGHT),
                 [(-.002,.043),(.003,.043),(.006,.040),(.002,.038),(-.002,.038)],
                 m['exhaust'], segments=28, longitudinal=True)['relay_near_only'] = True
        for mark in range(steps+1):
            angle = _dial_angle(mark / steps)
            length = .005 if mark % 2 == 0 else .003
            api.tube('Analog instrument tick', 'cabin', [
                (x - r*cos(angle), -.517, _DIAL_HEIGHT + r*sin(angle)) for r in (.036-length,.036)],
                .0011, m['plate'], near=True, sides=5)
        pivot = (x, -.514, _DIAL_HEIGHT)
        bpy.context.scene['relay_pivot_' + group] = (pivot[0], pivot[2], -pivot[1])
        outline = [(-.009,-.0025),(.006,-.002),(.034,-.0006),(.034,.0006),(.006,.002),(-.009,.0025)]
        needle = [(x+dx,-.514+depth,_DIAL_HEIGHT+dz) for depth in (-.0015,.0015) for dx,dz in outline]
        faces = [(j, j+6, (j+1)%6+6, (j+1)%6) for j in range(6)]
        faces.extend((tuple(range(6)), tuple(range(11,5,-1))))
        api.surface('Pivoting analog instrument needle', group, needle, faces, pigment, near=True)
        api.ring('Analog instrument spindle cap', 'cabin', (x,-.513,_DIAL_HEIGHT),
                 [(-.003,.003),(-.002,.005),(.002,.004),(.003,.001)], m['trim'],
                 segments=14, longitudinal=True)['relay_near_only'] = True
    _atlas_face(api, 'Radio LCD channel marking', print_material, (.038,-.4009,.783),
                (-.047,0.,0.), (0.,0.,.008), (133, 7,219,27))
    for x in (-.579,-.126,.132,.575):
        api.block('Air vent thumb slider', 'cabin', (x+.014,-.406,.825), (.027,.012,.011), m['dash'],
                  radius=.0015, near=True)
    for x in (-.055,.052):
        api.block('Upper glass demister vent', 'cabin', (x,-.760,.881), (.089,.032,.006), m['gasket'],
                  radius=.002, near=True)
        for vane in (-.010,0.,.010):
            api.block('Demister register', 'cabin', (x,-.760+vane,.885), (.079,.002,.003), m['trim'],
                      radius=0., near=True)
    api.block('Glove compartment release', 'cabin', (-.426,-.414,.772), (.089,.012,.023), m['gasket'],
              radius=.004, near=True)
    api.block('Glove compartment release lever', 'cabin', (-.426,-.406,.771), (.059,.010,.008), m['trim'],
              radius=.002, near=True)
    api.block('Lower console climate control surround', 'cabin', (0.,-.410,.686), (.194,.048,.045), m['trim'],
              radius=.007, near=True)
    for x in (-.060,0.,.060):
        api.ring('Mechanical climate dial', 'cabin', (x,-.381,.686),
                 [(-.008,.015),(0.,.015),(.005,.012),(.006,.001)], m['gasket'],
                 segments=16, longitudinal=True)['relay_near_only'] = True
        api.block('Climate dial registration mark', 'cabin', (x,-.373,.691), (.003,.002,.009), m['plate'],
                  radius=0., near=True)
    api.block('Horn pad insert', 'steering', (.382,-.353,.823), (.075,.007,.031), m['trim'],
              radius=.005, near=True)
    for i, x in enumerate(PEDAL_X):
        height = .461 + i * .012
        for offset in (-.010,.000,.010):
            api.block('Raised rubber pedal tread', 'cabin', (x,-.636-offset*.29,height+offset),
                      (.034,.004,.003), m['gasket'], radius=0., angle=-.31, near=True)


def _roof_and_rear_seating(api, m):
    fabric = api.material('Wool headliner', (.134,.128,.108), .94)
    api.patch('Inset fabric roof liner', 'cabin', lambda u,v:(
        .594*(2*u-1), -.455 + 1.975*v, 1.334 + .008*sin(pi*v) +
        (1.-(.594*(2*u-1)/.636)**2) * (.036+.030*sin(pi*v))), 12, 13, fabric, reverse=True)
    api.block('Interior dome lamp mounting frame', 'cabin', (0.,-.170,1.370), (.142,.083,.045), m['trim'],
              radius=.008, near=True)
    for a in (-1, 1):
        api.block('Stowed fabric sun visor', 'cabin', (a*.37,-.355,1.335), (.298,.148,.019), fabric,
                  radius=.008, angle=.09, near=True)
        api.block('Visor pivot mount', 'cabin', (a*.521,-.407,1.343), (.036,.037,.027), m['trim'],
                  radius=.004, near=True)
        api.block('Rear bench low head restraint', 'cabin', (a*.365,1.377,1.007), (.220,.132,.108), m['cloth'],
                  radius=.033, angle=REAR_SEAT_ANGLE, soft=True)
    api.tube('Split-fold rear backrest joint', 'cabin', [
        (.178, 1.344-.0905/cos(REAR_SEAT_ANGLE)-tan(REAR_SEAT_ANGLE)*(z-.723)-.001, z)
        for z in np.linspace(.564,.910,9)], .0028, m['belt'], near=True)
    for x in (-.110,.161):
        api.block('Rear bench buckle stalk', 'cabin', (x,1.149,.610), (.044,.068,.058), m['gasket'],
                  radius=.008, angle=.25, near=True)
        api.block('Rear bench buckle release', 'cabin', (x,1.144,.640), (.031,.034,.006), m['terminal'],
                  radius=.003, angle=.25, near=True)


def add_cabin_details(api, mats, folder):
    print_material = _instrument_prints(api, folder)
    _dashboard(api, mats, print_material)
    for side in (-1, 1):
        _door_cards(api, mats, print_material, side)
        _retaining_belts(api, mats, side)
    _roof_and_rear_seating(api, mats)
