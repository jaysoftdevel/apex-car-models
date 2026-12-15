"""Recessed cooling inlets and pressed front bumper details for Gritline 16."""

from math import cos, sin, tau


def _point(panel, u, v, inset=0):
    x, y, z = panel(u, v)
    return x, y + inset, z


def _perimeter(samples_wide, samples_high):
    return (
        [(i / samples_wide, 0.) for i in range(samples_wide)]
        + [(1., i / samples_high) for i in range(samples_high)]
        + [(1. - i / samples_wide, 1.) for i in range(samples_wide)]
        + [(0., 1. - i / samples_high) for i in range(samples_high)]
    )


def _opening_border(outside, opening):
    center_u, center_v, half_u, half_v = opening
    border = []
    for u, v in outside:
        du, dv = u - center_u, v - center_v
        scale = (abs(du / half_u)**5 + abs(dv / half_v)**5)**(-.2)
        border.append((center_u + du * scale, center_v + dv * scale))
    return border


def _strip(name, group, panel, rings, mat, surface, lods):
    columns = len(rings[0])
    vertices = [_point(panel, u, v, depth) for ring in rings for u, v, depth in ring]
    uv = [(u, v) for ring in rings for u, v, _ in ring]
    quads = []
    for row in range(len(rings) - 1):
        for col in range(columns):
            step = (col + 1) % columns
            quads.append((row * columns + col, row * columns + step,
                          (row + 1) * columns + step, (row + 1) * columns + col))
    section = surface(name, group, vertices, quads, mat, smooth=True, uv=uv)
    section['relay_lods'] = lods
    return section


def _traced_border(border, opening, scale, depth):
    center_u, center_v, _, _ = opening
    return [
        (center_u + (u - center_u) * scale, center_v + (v - center_v) * scale, depth)
        for u, v in border
    ]


def _recess(name, group, panel, opening, mat, m, surface):
    boundary = _perimeter(44, 12)
    border = _opening_border(boundary, opening)
    # Sample the original panel from the seam all the way to the opening so
    # the inlet can continue behind the sheet metal without an overlay.
    rings = [
        [(u + (a - u) * t, v + (b - v) * t, 0.)
         for (u, v), (a, b) in zip(boundary, border)]
        for t in (0., .20, .43, .64, .83, 1.)
    ]
    skin = _strip(name, group, panel, rings, mat, surface, (1., .74, .55))
    lip = [
        _traced_border(border, opening, scale, depth)
        for scale, depth in ((1., 0.), (.993, -.0022), (.975, -.0035), (.947, -.0021),
                             (.926, .0029), (.913, .0095))
    ]
    _strip('Rounded inset grille lip', group, panel, lip, m['trim'], surface, (1., .68, .47))
    duct = [
        _traced_border(border, opening, scale, depth)
        for scale, depth in ((.913, .0095), (.890, .020), (.882, .040), (.878, .044))
    ]
    _strip('Tapered inner cooling duct', group, panel, duct, m['intake'], surface, (1., .64, .48))
    # The dark core closes the back of the duct while leaving the louver
    # profiles and the inner edge of the opening visible from oblique views.
    perimeter = duct[-1]
    vertices = [_point(panel, u, v, depth) for u, v, depth in perimeter]
    vertices.append(_point(panel, opening[0], opening[1], .045))
    center = len(perimeter)
    triangles = [(col, (col + 1) % center, center) for col in range(center)]
    core = surface('Dark radiator core', group, vertices, triangles, m['intake'], smooth=True)
    core['relay_lods'] = (1., .6, .48)
    return skin


def _louver(panel, opening, fraction, profile, direction, group, mat, surface, *, near=False):
    center_u, center_v, half_u, half_v = opening
    vertices = []
    uv = []
    steps = 22 if direction == 'horizontal' else 8
    # Shorten each end against the same rounded-rectangle boundary used by
    # the painted opening. The extra clearance keeps the fins inside the lip.
    for step in range(steps + 1):
        length = 2. * step / steps - 1.
        for shift, depth in profile:
            axis = fraction + shift
            span = max(0., .888**5 - abs(axis)**5)**.2
            narrow = length * span
            across, high = (narrow, axis) if direction == 'horizontal' else (axis, narrow)
            vertices.append(_point(panel, center_u + across * half_u, center_v + high * half_v, depth))
            uv.append((step / steps, shift))
    sides = len(profile)
    faces = []
    for step in range(steps):
        for side in range(sides):
            nxt = (side + 1) % sides
            quad = (step * sides + side, step * sides + nxt,
                    (step + 1) * sides + nxt, (step + 1) * sides + side)
            faces.append(quad[::-1] if direction == 'horizontal' else quad)
    start = tuple(range(sides))
    end = tuple(steps * sides + i for i in range(sides))
    faces.extend((start, end[::-1]) if direction == 'horizontal' else (start[::-1], end))
    blade = surface(
        'Folded cooling vane' if not near else 'Recessed radiator fin',
        group, vertices, faces, mat, uv=uv, near=near,
    )
    blade['relay_lods'] = (1., .70, .44)


def front_fascia(m, panel, surface):
    """Replace the original painted front and its cooling grille overlay."""
    opening = (.5, .47, .170, .213)
    group = 'body'
    _recess('Pressed front fascia with an open center', group, panel, opening, m['paint'], m, surface)
    profile = ((-.034, .020), (-.025, .014), (.005, .012), (.033, .017), (.034, .027))
    for fraction in (-.68, -.405, -.135, .135, .405, .68):
        _louver(panel, opening, fraction, profile, 'horizontal', group, m['trim'], surface)
    brace = ((-.014, .037), (-.014, .029), (.014, .029), (.014, .037))
    for fraction in (-.60, -.30, 0., .30, .60):
        _louver(panel, opening, fraction, brace, 'vertical', group, m['darksteel'], surface, near=True)


def front_bumper(m, panel, surface, block):
    """Build the stock textured bumper around the lower inlet."""
    opening = (.5, .365, .218, .171)
    group = 'bumper_front'
    _recess('Molded bumper with lower cooling inlet', group, panel, opening, m['trim'], m, surface)
    profile = ((-.028, .023), (-.021, .014), (.013, .013), (.029, .019), (.025, .033))
    for i in range(-6, 7):
        _louver(panel, opening, i * .121, profile, 'vertical', group, m['darksteel'], surface)
    fins = ((-.016, .039), (-.016, .036), (.016, .036), (.016, .039))
    for fraction in (-.68, -.41, -.14, .14, .41, .68):
        _louver(panel, opening, fraction, fins, 'horizontal', group, m['steel'], surface, near=True)

    # The old stock cover uses blank side inserts beside the intake.
    for center in (.181, .819):
        insert = (center, .426, .053, .088)
        outside = _perimeter(12, 8)
        border = _opening_border(outside, insert)
        trim = [_traced_border(border, insert, scale, depth)
                for scale, depth in ((1., -.0006), (.987, -.0015), (.949, -.0026),
                                     (.907, -.0022), (.865, -.0012))]
        _strip('Molded bumper blanking insert seal', group, panel, trim, m['gasket'], surface, (1., .64, .45))
        cover = [_traced_border(border, insert, scale, depth)
                 for scale, depth in ((.867, -.0016), (.801, -.0031), (.56, -.0034), (.005, -.0034))]
        _strip('Period bumper blanking insert', group, panel, cover, m['liner'], surface, (1., .64, .45))
        cap = _point(panel, center, .426, -.0034)
        block('Bumper blanking insert captive fastener', group, cap, (.007, .004, .006),
              m['darksteel'], radius=.001, near=True)


def front_reflectors(m, group, center, sign, fascia_point, surface, block):
    """Stamp two reflector cups behind the existing clear cover."""
    def optical_surface(cross, height):
        return fascia_point(1, cross, height)

    cups = ((-.088, .588, .096, .052), (.103, .582, .077, .042))
    for offset, height, half_width, half_height in cups:
        cross = center + sign * offset
        contour = [(cross + half_width * cos(tau * i / 30),
                    height + half_height * sin(tau * i / 30)) for i in range(30)]
        aperture = (cross, height, half_width, half_height)
        seal = [_traced_border(contour, aperture, scale, -depth)
                for scale, depth in ((1.02, .023), (1., .029), (.966, .031), (.911, .032))]
        _strip('Inset optical aperture gasket', group, optical_surface, seal, m['gasket'], surface, (1., .66, .47))
        facets = []
        for scale, depth in ((.918, .031), (.848, .030), (.715, .027), (.51, .0238), (.23, .0218), (.035, .0213)):
            ring = _traced_border(contour, aperture, scale, -depth)
            facets.append([
                (u, v, inset + .0013 * cos(tau * i / 5) * scale * (1. - scale))
                for i, (u, v, inset) in enumerate(ring)
            ])
        _strip('Stamped halogen reflector cup', group, optical_surface, facets, m['projector'], surface, (1., .71, .48))
        bulb = fascia_point(1, cross, height, .028)
        block('Inset halogen bulb shield', group, bulb, (.019, .008, .015), m['projector'], radius=.005, near=True)
        foot = fascia_point(1, cross, height - .009, .026)
        block('Halogen bulb support', group, foot, (.007, .006, .013), m['darksteel'], radius=.001, near=True)
