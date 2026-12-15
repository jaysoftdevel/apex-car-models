"""Form the bonnet, lamp pockets and bumper around a common rounded nose."""

from dataclasses import dataclass
from math import cos, pi, sin, tau

import bpy
from mathutils import Matrix, Vector

from build_gritline_front_details import _louver, _recess, _strip


@dataclass(frozen=True)
class NoseStyle:
    hood_height: float
    hood_crown: float
    edge_radius: float
    bumper_height: float
    plan_sweep: float
    hood_seam: float
    upper_grille: tuple
    lower_grille: tuple
    headlamp: tuple
    reflectors: int
    grille_bars: int
    painted_bumper: bool
    lamp_shape: float = 4.
    lamp_rise: float = .0


STYLES = {
    'Compact': NoseStyle(.690, .021, .049, .450, .263, .75, (.5,.48,.116,.166),
                        (.5,.32,.196,.146), (.211,.60,.113,.253), 1, 4, True, 2.7),
    'Hatchback': NoseStyle(.699, .025, .049, .451, .252, .79, (.5,.49,.130,.166),
                          (.5,.35,.204,.155), (.211,.57,.110,.207), 2, 5, False, 4.2),
    'Sedan': NoseStyle(.711, .030, .042, .436, .230, .76, (.5,.48,.150,.200),
                       (.5,.32,.221,.130), (.195,.61,.110,.156), 2, 7, True, 5.2, .034),
    'Wagon': NoseStyle(.713, .023, .044, .453, .238, .82, (.5,.45,.146,.203),
                       (.5,.35,.199,.151), (.193,.57,.102,.219), 1, 6, True, 4.5),
    'Roadster': NoseStyle(.647, .019, .064, .417, .284, .73, (.5,.36,.158,.147),
                          (.5,.32,.267,.158), (.208,.56,.117,.141), 2, 3, True, 2.4, .115),
    'Van': NoseStyle(.728, .012, .050, .479, .215, .84, (.5,.43,.143,.213),
                     (.5,.37,.177,.155), (.199,.63,.104,.255), 1, 5, False, 4.3),
    'Pickup': NoseStyle(.732, .033, .045, .483, .235, .81, (.5,.44,.155,.245),
                        (.5,.32,.188,.139), (.195,.62,.103,.179), 2, 4, False, 5.),
}


def smoothstep(t):
    t = min(1., max(0., t))
    return t*t*(3.-2.*t)


def mix(a, b, t):
    return a+(b-a)*t


def compact_station(y):
    t = min(1., max(0., (-y-1.60)/.32))
    return y+.100*t**3*(10.-t*(15.-6.*t))


class Nose:
    def __init__(self, api, style, compact):
        self.api = api
        self.style = style
        self.compact = compact

    def face(self, u, v, *, unshifted=False):
        api, style = self.api, self.style
        angle = pi*(u-.5)
        cross = sin(angle)
        sweep = cos(angle)
        side_top = api.belt(api.FASCIA_JOIN)
        top = mix(style.hood_height, side_top, abs(cross)**2)
        radius = style.edge_radius*(.37+.63*sweep)
        base = api.sill(api.FASCIA_JOIN)+.005
        seam = style.bumper_height-.008*cross*cross
        if v < 0.:
            t = -v
            z = mix(seam, base, t)
            draw = .030*sin(pi*t)**.80-.034*t*t
        elif v <= .80:
            t = v/.80
            z = mix(seam, top-radius, t)
            draw = -.012*sin(pi*t*.5)**2
        else:
            t = (v-.80)/.20
            roundover = pi*t*.5
            z = top-radius*(1.-sin(roundover))
            draw = -.012-style.edge_radius*(1.-cos(roundover))
        overhang = sweep*(style.plan_sweep+draw)
        y = -api.FASCIA_JOIN-overhang
        # Match the skin at the side joins, and follow its longitudinal
        # tangent as the rounded front corners turn toward the lamps.
        side_width = api.side(api.FASCIA_JOIN, z, 1)[0]
        taper = .185*overhang*abs(cross)**3
        x = cross*(side_width-taper)
        return (x, compact_station(y) if self.compact and not unshifted else y, z)

    def hood(self, u, progress):
        api, style = self.api, self.style
        cross = sin(pi*(u-.5))
        front = self.face(u, 1., unshifted=True)
        cowl = (api.width(api.COWL)*cross, -api.COWL,
                api.belt(api.COWL)+.016*(1.-cross*cross))
        side_station = mix(api.COWL, api.FASCIA_JOIN, progress)
        side = api.side(side_station, api.belt(side_station), 1)
        eased = smoothstep(progress)
        hood_height = mix(cowl[2], front[2], eased)
        field = (1.-cross*cross)
        fullness = style.hood_crown*field*sin(pi*progress)**2
        y = mix(cowl[1], front[1], progress)
        x = cross*side[0]+(front[0]-cross*api.width(api.FASCIA_JOIN))*eased
        side_interpolated = mix(api.belt(api.COWL),api.belt(api.FASCIA_JOIN),eased)
        z = hood_height+fullness+abs(cross)**8*(side[2]-side_interpolated)
        return x, compact_station(y) if self.compact else y, z

    def seam(self, progress):
        inner = self.style.hood_seam-.041*smoothstep(progress)
        return (.5-inner*.5, .5+inner*.5)


def _materials():
    names = {'paint':'Paint', 'trim':'Textured trim', 'gasket':'Weather seal',
             'under':'Undertray', 'intake':'Grille inlet', 'darksteel':'Wheel barrels',
             'steel':'Wheel spokes', 'bright':'Brake steel', 'liner':'Optical liner',
             'projector':'Head projector', 'head':'Head cover', 'indicator':'Indicator lens',
             'silver':'Desilvered mirror', 'plate':'Plate'}
    return {key:bpy.data.materials[name] for key, name in names.items()}


def _remove_stock_front(scene, paint):
    body = ('Crowned bolt-on hood pressing', 'Flush hood to fender gap', 'Hood cross-car gap',
            'Pressed front fascia with an open center', 'Fascia and bumper panel gap',
            'Folded cooling vane', 'Recessed radiator fin', 'Rounded inset grille lip',
            'Tapered inner cooling duct', 'Dark radiator core')
    for obj in list(scene.objects):
        if obj.type != 'MESH':
            continue
        group = obj.get('relay_group', '')
        if (group == 'bumper_front' or group.startswith(('headlamp_', 'signal_front_')) or
                (group in ('body', 'hood_trim') and obj.name.startswith(body))):
            bpy.data.objects.remove(obj, do_unlink=True)
        elif obj.name.startswith(('Fair lower body shoulder', 'Rolled wheel arch lip')):
            # Use the same exterior finish through the rolled return on each
            # fender. Internal chassis rails and shadowed liners are separate.
            for slot in obj.material_slots:
                if slot.material and slot.material.name == 'Repair primer':
                    slot.material = paint


def _hood(nose, api, m):
    def part(u, v, section):
        left, right = nose.seam(v)
        a, b = ((0.,left),(left,right),(right,1.))[section]
        return nose.hood(mix(a, b, u), v)

    for index in range(3):
        wing = index != 1
        group = 'body' if wing else 'hood_trim'
        label = 'Continuous fender crown' if wing else 'Smooth crowned bonnet panel'
        obj = api.patch(label, group, lambda u,v:part(u,v,index), 18 if wing else 42, 30,
                        m['paint'], reverse=True)
        obj['relay_lods'] = (1., .73, .49)
    for side in (-1, 1):
        path = [nose.hood(nose.seam(i/60)[int(side > 0)],i/60) for i in range(61)]
        api.tube('Shallow bonnet side shutline', 'body', path, .00165, m['gasket'])
    for progress in (.014, .997):
        a, b = nose.seam(progress)
        path = [nose.hood(mix(a,b,i/54),progress) for i in range(55)]
        api.tube('Shallow bonnet cross-car shutline', 'body', path, .00155, m['gasket'])
    for u in (.359,.641):
        pos = Vector(nose.hood(u,.072))
        api.block('Flush slot washer jet', 'hood_trim', pos+Vector((0.,0.,.002)),
                  (.018,.012,.008), m['trim'], radius=.002, near=True)


def _rings(u, v, width, height, power, layers, *, rise=0., bank=1):
    for scale, depth in layers:
        ring = []
        for i in range(48):
            angle = tau*i/48
            c, s = cos(angle), sin(angle)
            along = (1. if c>=0. else -1.)*abs(c)**(2./power)*scale
            across = (1. if s>=0. else -1.)*abs(s)**(2./power)*scale
            ring.append((u+along*width,v+across*height+rise*along*bank,depth))
        yield ring


def _insert(api, face, name, group, mat, u, v, width, height, power, layers, rise=0., bank=1):
    rings = list(_rings(u,v,width,height,power,layers,rise=rise,bank=bank))
    _strip(name, group, face, rings, mat, api.surface, (1.,.72,.47))
    if layers[-1][0] > .13:
        return
    points = []
    for a,b,depth in rings[-1]:
        x,y,z = face(a,b)
        points.append((x,y+depth,z))
    depth = layers[-1][1]
    x,y,z = face(u,v)
    center = len(points)
    faces = [(i,(i+1)%center,center) for i in range(center)]
    api.surface(name+' center',group,points+[(x,y+depth,z)],faces,mat,smooth=True)


def _locator(scene, name, face, u, v, half_width, half_height):
    obj = next(obj for obj in scene.objects if obj.get('relay_optic')==name)
    across = Vector(face(u+.006,v))-Vector(face(u-.006,v))
    up = Vector(face(u,v+.008))-Vector(face(u,v-.008))
    outward = across.cross(up).normalized()
    right = across.normalized()
    vertical = outward.cross(right).normalized()
    position = Vector(face(u,v))+outward*.041
    # Local X and Y carry aperture size. Local Z aims the in-game light.
    width = (Vector(face(u+half_width,v))-Vector(face(u-half_width,v))).length*.5
    height = (Vector(face(u,v+half_height))-Vector(face(u,v-half_height))).length*.5
    obj.matrix_world = Matrix(((*(right*width),0), (*(vertical*height),0),
                               (*outward,0), (*position,1))).transposed()


def _lights(nose, api, m, scene):
    style = nose.style
    face = nose.face
    u0, v, width, height = style.headlamp
    for sign, bank, u in ((-1,'neg',u0),(1,'pos',1-u0)):
        group = 'headlamp_'+bank
        for label, material, layers in (
            ('Flush headlamp gasket', m['gasket'], ((1.06,-.001),(1.04,-.006),(.96,-.009),(.93,-.010))),
            ('Opaque headlamp backing',m['liner'],((.98,-.010),(.76,-.012),(.08,-.013))),
            ('Molded headlamp glass',m['head'],((.949,-.020),(.86,-.024),(.65,-.027),(.08,-.029))),
        ):
            _insert(api,face,label,group,material,u,v,width,height,style.lamp_shape,layers,
                    style.lamp_rise,sign)
        cups = ((0., .80),) if style.reflectors==1 else ((-.425,.40),(.425,.37))
        for shift, scale in cups:
            cx = u+shift*width*sign
            cz = v+style.lamp_rise*shift
            cup = (.18 if style.lamp_shape>=5. else .34)+height*.53
            _insert(api,face,'Pressed lamp reflector',group,m['projector'],cx,cz,width*scale,
                    min(height*.75,cup),2.3,((1.,-.019),(.86,-.020),(.67,-.017),(.11,-.014)))
            point = Vector(face(cx,cz))
            point.y -= .021
            api.block('Recessed halogen bulb shield',group,point,(.018,.006,.012),m['silver'],radius=.004,near=True)
        signal_u = u+sign*(width+.029)
        signal_v = v-.041+style.lamp_rise*.82
        signal_group='signal_front_'+bank
        _insert(api,face,'Wraparound amber marker base',signal_group,m['gasket'],signal_u,signal_v,
                .025,.117,3.8,((1.,-.001),(.93,-.004),(.82,-.006)))
        _insert(api,face,'Wraparound amber marker lens',signal_group,m['indicator'],signal_u,signal_v,
                .021,.103,3.5,((1.,-.008),(.81,-.010),(.08,-.013)))
        _locator(scene,'head/'+bank,face,u,v,width*.72,height*.63)
        _locator(scene,'front_signal/'+bank,face,signal_u,signal_v,.016,.076)


def _skin_normals(obj, surface):
    # Use the pressed surface tangent at each vertex. The grille surrounds
    # have a nonuniform mesh so averaging face normals can leave fan patterns.
    mesh=obj.data
    normals=[(0.,0.,0.)]*len(mesh.vertices)
    uv=mesh.uv_layers.active.data
    step=.00075
    for loop in mesh.loops:
        u,v=uv[loop.index].uv
        across=Vector(surface(min(1.,u+step),v))-Vector(surface(max(0.,u-step),v))
        height=Vector(surface(u,min(1.,v+step)))-Vector(surface(u,max(0.,v-step)))
        normals[loop.vertex_index]=across.cross(height).normalized()
    mesh.normals_split_custom_set_from_vertices(normals)


def _bumper(nose, api, m, style_name):
    style=nose.style
    paint=m['paint'] if style.painted_bumper else m['trim']
    face=nose.face
    lower=lambda u,v:face(u,v-1.)
    impact=_recess('Rounded lower impact cover','bumper_front',lower,style.lower_grille,paint,m,api.surface)
    nose_skin=_recess('Swept upper nose panel','body',face,style.upper_grille,m['paint'],m,api.surface)
    _skin_normals(impact,lower)
    _skin_normals(nose_skin,face)
    top_profile=((-.027,.021),(-.021,.014),(.011,.013),(.027,.018),(.026,.028))
    for i in range(style.grille_bars):
        fraction=mix(-.69,.69,i/(style.grille_bars-1))
        bar_color=m['bright'] if style_name=='Sedan' and i in (0,style.grille_bars-1) else m['trim']
        _louver(face,style.upper_grille,fraction,top_profile,'horizontal','body',bar_color,api.surface)
    horizontal=style_name in {'Roadster','Van','Pickup'}
    direction='horizontal' if horizontal else 'vertical'
    rows=5 if horizontal else 13
    for i in range(rows):
        fraction=mix(-.74,.74,i/(rows-1))
        _louver(lower,style.lower_grille,fraction,top_profile,direction,'bumper_front',m['darksteel'],api.surface)
    seam=[face(i/76,0.) for i in range(77)]
    api.tube('Bumper and body separation bead','body',seam,.0023,m['gasket'])

    def bottom(u,v):
        x,y,z=face(u,-1.)
        return x*(1.-.052*v),y+.110*v,z+.021*v

    api.patch('Rolled lower bumper return','bumper_front',bottom,52,5,m['under'],reverse=True)
    _insert(api,lower,'Recessed front registration holder','bumper_front',m['gasket'],.5,.770,
            .102,.116,4.0,((1.,-.002),(.96,-.008),(.10,-.009)))
    _insert(api,lower,'Front registration panel','bumper_front',m['plate'],.5,.770,
            .088,.084,4.3,((1.,-.011),(.96,-.014),(.07,-.015)))
    for u in (.433,.567):
        point=Vector(lower(u,.769))
        point.y-=.016
        api.block('Flush registration fastener','bumper_front',point,(.005,.004,.006),m['bright'],radius=.001,near=True)
    for u in (.199,.801):
        lens_height=.103 if style_name in {'Compact','Roadster'} else .070
        lens_width=.040 if style_name in {'Van','Pickup'} else .031
        power=2.2 if style_name in {'Compact','Roadster'} else 4.4
        _insert(api,lower,'Flush lower bumper access insert','bumper_front',m['liner'],u,.387,
                lens_width,lens_height,power,((1.06,-.001),(1.,-.005),(.88,-.008),(.09,-.010)))


def apply(scene, api, style_name):
    """Replace the fitted front surfaces while retaining the chassis hardpoints."""
    m=_materials()
    _remove_stock_front(scene,m['paint'])
    nose=Nose(api,STYLES[style_name],style_name=='Compact')
    _hood(nose,api,m)
    _bumper(nose,api,m,style_name)
    _lights(nose,api,m,scene)
    bpy.context.view_layer.update()
