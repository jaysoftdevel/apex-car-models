"""Engine-bay parts revealed when the Gritline's hood or bumper breaks away."""


def build(m, block, tube, patch):
    group = 'engine_bay'
    block('Pressed engine cradle', group, (0, -1.279, .372), (1.328, .751, .092), m['under'], radius=.028)
    for sign in (-1, 1):
        x = sign*.644
        block('Folded front chassis rail', group, (x, -1.315, .477), (.114, .844, .134), m['primer'], radius=.018)
        block('Upper strut mount flange', group, (x, -1.264, .649), (.149, .199, .036), m['darksteel'], radius=.017)
        block('Strut top bearing', group, (x, -1.264, .669), (.074, .076, .023), m['trim'], radius=.010)
        block('Strut retaining nut', group, (x, -1.264, .686), (.026, .026, .019), m['lug'], radius=.002, near=True)
    block('Transverse inline-four iron block', group, (-.114, -1.266, .507), (.648, .440, .246), m['darksteel'], radius=.024)
    block('Pressed steel oil sump', group, (-.115, -1.273, .413), (.586, .353, .094), m['under'], radius=.021)
    block('Machined cylinder head', group, (-.114, -1.256, .626), (.670, .349, .056), m['rotor'], radius=.012)
    block('Cast 1.6-litre valve cover', group, (-.114, -1.249, .672), (.649, .292, .072), m['exhaust'], radius=.018)
    block('Manual transaxle case', group, (.400, -1.217, .514), (.374, .420, .261), m['rotor'], radius=.044)
    for x in (.287, .347, .414, .474, .531):
        block('Cast transaxle housing web', group, (x, -1.222, .615), (.018, .332, .057), m['exhaust'], radius=.007)
    for x in (-.340, -.192, -.044, .104):
        block('Valve cover fastener', group, (x, -1.333, .710), (.014, .014, .007), m['lug'], radius=.001, near=True)
        tube('Exhaust manifold runner', group, [(x, -1.389, .608), (x, -1.470, .576),
             (x*.81, -1.480, .486), (x*.61, -1.465, .435)], .020, m['exhaust'], near=True, sides=8)
        tube('Numbered ignition lead', group, [(x, -1.225, .713), (x, -1.189, .730),
             (x*.93, -1.106, .688), (-.432, -1.075+(x+.34)*.1, .680)], .006, m['trim'], near=True)
    block('Quarter-turn oil cap', group, (.152, -1.260, .716), (.055, .061, .025), m['gasket'], radius=.008)
    block('Stamped runner heat shield', group, (-.138, -1.509, .529), (.553, .039, .135), m['rotor'], radius=.013)

    # Keep the heat exchangers below the nose glazing and the assembly behind the grille.
    block('Crossflow radiator header tanks', group, (0, -1.762, .525), (1.062, .069, .251), m['under'], radius=.015)
    block('Aluminium radiator core', group, (0, -1.806, .526), (.965, .034, .195), m['darksteel'], radius=.003)
    for index in range(10):
        height = .445+index*.018
        block('Horizontal radiator cooling tube', group, (0, -1.825, height), (.949, .010, .0045), m['exhaust'], radius=0, near=True)
    tube('Top radiator return hose', group, [(.445, -1.737, .601), (.414, -1.611, .609),
         (.311, -1.484, .614), (.162, -1.396, .642)], .026, m['trim'], sides=10)
    block('Airbox lower housing', group, (-.465, -1.498, .600), (.300, .260, .127), m['under'], radius=.015)
    block('Clipped air filter lid', group, (-.465, -1.498, .661), (.302, .261, .037), m['trim'], radius=.010)
    for y in (-1.588, -1.508, -1.428):
        block('Airbox retaining clip', group, (-.312, y, .656), (.010, .027, .031), m['lug'], radius=.002, near=True)
    intake = [(-.477, -1.629, .643), (-.464, -1.697, .634), (-.353, -1.723, .609)]
    tube('Cold air feed snorkel', group, intake, .036, m['trim'], sides=10)
    tube('Intake duct to throttle body', group, [(-.463, -1.363, .667), (-.417, -1.298, .662),
         (-.425, -1.198, .670)], .033, m['gasket'], sides=10)

    block('Battery case', group, (.528, -1.527, .567), (.230, .235, .168), m['under'], radius=.011)
    block('Battery snap lid', group, (.528, -1.527, .649), (.233, .244, .028), m['trim'], radius=.008)
    block('Battery hold-down strap', group, (.521, -1.532, .666), (.028, .256, .012), m['darksteel'], radius=.002)
    for x, mat in ((.451, m['terminal']), (.600, m['darksteel'])):
        block('Insulated battery terminal', group, (x, -1.587, .673), (.032, .046, .021), mat, radius=.004, near=True)
        tube('Battery lead behind the tray', group, [(x, -1.592, .674), (x, -1.635, .657),
             (x-.012, -1.680, .625)], .009, m['gasket'], near=True)
    block('Washer reservoir', group, (.590, -1.771, .509), (.161, .159, .167), m['plate'], radius=.030)
    block('Washer reservoir cap', group, (.562, -1.733, .615), (.066, .059, .019), m['trim'], radius=.006, near=True)

    def bulkhead(u, v):
        x = 1.334*(u-.5)
        return (x, -.934-.028*v-.042*(2*u-1)**2, .404+.327*v)

    patch('Engine-side cowl insulation', group, bulkhead, 20, 5, m['under'], reverse=True)
