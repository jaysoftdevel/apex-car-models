"""Rear pressings, door protection, and combination light lenses for Gritline 16."""

from math import copysign, cos, exp, pi, sin, tau


GLYPHS = {
    '0': (((0., .13), (0., .87), (.18, 1.), (.82, 1.), (1., .87), (1., .13), (.82, 0.), (.18, 0.)),),
    '1': (((.2, .75), (.55, 1.), (.55, 0.)), ((.12, 0.), (1., 0.))),
    '4': (((.72, 0.), (.72, 1.), (0., .33), (1., .33)),),
    '6': (((.91, .94), (.68, 1.), (.19, .85), (0., .45), (0., .14), (.20, 0.), (.80, 0.),
           (1., .16), (.94, .42), (.71, .55), (.14, .49), (0., .37)),),
    'A': (((0., 0.), (.45, 1.), (.56, 1.), (1., 0.)), ((.23, .42), (.77, .42))),
    'E': (((1., 1.), (0., 1.), (0., 0.), (1., 0.)), ((0., .52), (.82, .52))),
    'G': (((1., 1.), (0., 1.), (0., 0.), (1., 0.), (1., .48), (.56, .48)),),
    'I': (((.5, 0.), (.5, 1.)),),
    'L': (((0., 1.), (0., 0.), (1., 0.)),),
    'N': (((0., 0.), (0., 1.), (1., 0.), (1., 1.)),),
    'R': (((0., 0.), (0., 1.), (.86, 1.), (1., .74), (.88, .53), (0., .53)),
          ((.43, .53), (1., 0.))),
    'T': (((0., 1.), (1., 1.)), ((.5, 1.), (.5, 0.))),
}


def _ease(value):
    value = max(0., min(1., value))
    return value * value * (3. - 2. * value)


def side_trim(m, p, sign):
    def molding(u, v):
        taper = .03 + .97 * _ease(min(u, 1. - u) / .045)
        section = 2. * v - 1.
        shoulder = max(0., 1. - abs(section) ** 3) ** .68
        return p.side(-.772 + 1.500 * u, .481 + .024 * section * taper,
                      sign, .001 + .015 * shoulder * taper)

    p.patch('Tapered door impact molding', 'body', molding, 50, 8, m['trim'],
            reverse=sign > 0)
    p.tube('Recessed line on door molding', 'body',
           [molding(.045 + .91 * i / 30., .32) for i in range(31)],
           .0016, m['gasket'], sides=5)


def end_panels(m, p):
    """Use the production fascia coordinates for every hatch and bumper fitting."""
    def position(k, height, depth=0.):
        return p.fascia_point(-1, k, height, depth)

    def hatch_depth(k, height):
        plate = (abs(k / .248) ** 6 + abs((height - .565) / .071) ** 6) ** (1. / 6.)
        grip = (abs(k / .139) ** 4 + abs((height - .688) / .030) ** 4) ** .25
        swage = .0032 * exp(-((height - .752) / .027) ** 2) * max(0., 1. - k * k)
        return swage - .032 * (1. - _ease((plate - .75) / .25)) - .014 * (1. - _ease(grip))

    def hatch(u, v):
        across = 2. * u - 1.
        k = across * (.48 + .52 * across * across)
        lower = .451 - .008 * k * k
        upper = .805 - .037 * k * k
        height = lower + (upper - lower) * v
        return position(k, height, hatch_depth(k, height))

    cover = p.patch('Pressed tailgate with integrated plate and handle pockets', 'rear_deck', hatch,
                    68, 38, m['paint'], reverse=True)
    cover['relay_lods'] = (1., .30, .14)
    p.tube('Tailgate lower shut line', 'rear_deck', [hatch(i / 60., .035) for i in range(61)],
           .0024, m['gasket'])
    p.tube('Molded rear hatch glass seal', 'body', [hatch(i / 60., .996) for i in range(61)],
           .006, m['gasket'])

    p.face_insert('Recessed rear number plate backing', 'rear_deck', -1, 0., .565,
                  .191, .050, -.027, m['gasket'])
    p.face_insert('Stamped unbranded rear plate', 'rear_deck', -1, 0., .565,
                  .181, .042, -.022, m['plate'])
    for k in (-.148, .148):
        p.block('Rear plate captive screw', 'rear_deck', position(k, .589, -.015),
                (.007, .005, .006), m['exhaust'], radius=.001, near=True)

    p.face_insert('Rear hatch handle grip pocket', 'rear_deck', -1, 0., .688,
                  .108, .017, -.009, m['gasket'])
    p.patch('Curved pull handle in hatch recess', 'rear_deck', lambda u, v: position(
        .100 * (2. * u - 1.), .688 + .014 * v, .004 * sin(pi * u) + .008 * sin(pi * v)),
        16, 5, m['trim'], reverse=True)
    p.face_insert('Tailgate lock cylinder', 'rear_deck', -1, .146, .686,
                  .013, .010, .004, m['rotor'])
    p.block('Tailgate lock slot', 'rear_deck', position(.146, .686, .008),
            (.006, .004, .002), m['gasket'], radius=0., near=True)

    _lettering(p, position, 'AR 1604', 'Embossed rear registration mark',
               .127, .549, -.014, .038, .026, .035, .00165, m['darksteel'])
    _lettering(p, position, 'GRITLINE', 'Raised Gritline lettering',
               -.272, .716, .006, .032, .020, .021, .00115, m['cap'])
    bottom = p.sill(-p.FASCIA_JOIN) + .005

    def upper(k):
        return .468 - .013 * k * k

    def bumper_bulge(v):
        return .043 * sin(pi * v) ** .75

    def bumper(u, v):
        k = 2. * u - 1.
        return position(k, bottom + (upper(k) - bottom) * v, bumper_bulge(v))

    def bumper_return(u, v, top):
        x, y, z = bumper(u, float(top))
        return x * (1. - .054 * v), y - .152 * v, z + (.014 if top else .027) * v

    p.patch('Rear impact cover with swept wraparound corners', 'bumper_rear', bumper,
            45, 11, m['trim'], reverse=True)
    p.patch('Rear bumper upper return', 'bumper_rear', lambda u, v: bumper_return(u, v, True),
            40, 3, m['trim'], reverse=True)
    p.patch('Rear bumper lower return', 'bumper_rear', lambda u, v: bumper_return(u, v, False),
            40, 3, m['under'])
    p.tube('Cross-car rear bumper molding', 'bumper_rear', [bumper(i / 60., .78) for i in range(61)],
           .008, m['trim'])

    def loading_pad(u, v):
        x, y, z = bumper_return(.21 + .58 * u, .025 + v * .36, True)
        edge = sin(pi * u) * sin(pi * v)
        return x, y, z + .001 + .005 * edge ** .45

    p.patch('Molded bumper luggage loading pad', 'bumper_rear', loading_pad, 21, 5,
            m['gasket'], reverse=True)
    for i in range(15):
        u = .07 + i * .86 / 14.
        p.tube('Raised luggage pad rib', 'bumper_rear', [loading_pad(u, v) for v in (.18, .48, .81)],
               .0018, m['trim'], near=True, sides=5)

    # Keep passive bumper reflectors out of the game's powered tail/brake optics.
    reflector_material = p.material('Rear bumper reflector', (.29, .017, .014), .32, .03, .17)
    for sign in (-1, 1):
        def reflector(u, v, scale, depth):
            angle = tau * u
            radius = scale * (1. - .999 * v)
            x, z = cos(angle), sin(angle)
            k = sign * .778 + .105 * copysign(abs(x) ** .42, x) * radius
            h = .359 + .021 * copysign(abs(z) ** .42, z) * radius
            section = (h - bottom) / (upper(k) - bottom)
            return position(k, h, bumper_bulge(section) + depth + .003 * v)

        p.patch('Rear bumper reflector seal', 'bumper_rear', lambda u, v: reflector(u, v, 1., .004),
                24, 3, m['gasket'], reverse=True)
        p.patch('Fitted rear bumper retroreflector', 'bumper_rear', lambda u, v: reflector(u, v, .85, .009),
                24, 3, reflector_material, reverse=True)


def _lettering(p, position, text, label, left, bottom, depth, spacing, width, height, radius, material):
    # Looking at the hatch from behind, positive model X is to the left.
    for i, character in enumerate(text):
        for stroke in GLYPHS.get(character, ()):
            p.tube(label, 'rear_deck',
                   [position(left - spacing * i - width * x, bottom + height * z, depth)
                    for x, z in stroke], radius, material, loop=character == '0', near=True, sides=5)


def tail_lenses(m, p, center, rear, signal):
    # Sliced lens sections retain the combination lamp envelope and attachment
    # positions, while molded ribs create alternating horizontal highlights.
    def add(name, group, center_z, half_width, half_height, base_depth, material, ridges):
        def lens(u, v):
            t = .999 * (2. * v - 1.)
            s = 2. * u - 1.
            exponent = 2. / .41
            width = half_width * (1. - abs(t) ** exponent) ** (1. / exponent)
            r = (abs(s * width / half_width) ** exponent + abs(t) ** exponent) ** (1. / exponent)
            fade = max(0., 1. - r * r)
            flute = .5 - .5 * cos(tau * (v * ridges + .12 * s))
            return p.fascia_point(-1, center + s * width, center_z + t * half_height,
                                  base_depth + (.0018 + .0012 * flute) * fade)

        obj = p.patch(name, group, lens, 15, 5 * ridges, material, reverse=True)
        obj['relay_lods'] = (1., .42, .22)

    add('Molded rear brake and running lens with optical ribs', rear, .712,
        .156, .037, .036, m['tail'], 5)
    add('Fluted reversing chamber cover', rear, .605, .155, .020, .034, m['reverse'], 3)
    add('Molded amber signal lens with optical ribs', signal, .650,
        .155, .021, .036, m['indicator'], 3)
