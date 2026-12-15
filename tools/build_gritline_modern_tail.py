"""Fitted modern rear combinations and low-profile closures for the Gritline family."""

from dataclasses import dataclass
from math import copysign, cos, exp, pi, sin, tau

import bpy
from mathutils import Matrix, Vector
from mathutils.bvhtree import BVHTree


@dataclass(frozen=True)
class Lamp:
    x: float
    z: float
    width: float
    height: float
    tilt: float
    bevel: float
    running: tuple
    signal: tuple
    reverse: tuple


# Paths are viewed from behind, inboard to outboard for each combination.
LAMPS = {
    'Compact': Lamp(.583,.670,.152,.064,.045,3.8,
                    (((-.81,.29),(.58,.29),(.78,.05),(.78,-.31)),),
                    ((-.05,-.27),(.47,-.27)), ((-.69,-.27),(-.32,-.27))),
    'Hatchback': Lamp(.573,.670,.168,.075,.10,4.1,
                     (((-.75,.45),(.61,.45),(.78,.17),(.78,-.39),(.55,-.56),(-.23,-.56)),),
                     ((-.31,-.14),(.48,-.14)), ((-.67,-.14),(-.44,-.14))),
    'Sedan': Lamp(.553,.671,.192,.052,.21,4.8,
                 (((-.84,.45),(.07,.38),(.80,.44)), ((-.75,-.04),(.11,-.11),(.65,-.04))),
                 ((.25,-.53),(.70,-.53)), ((-.71,-.53),(-.10,-.53))),
    'Wagon': Lamp(.630,.665,.118,.100,.02,3.7,
                 (((-.64,.51),(.50,.62),(.72,.40),(.72,-.53),(.48,-.64)),),
                 ((-.59,-.34),(.25,-.34)), ((-.56,.04),(.25,.04))),
    'Roadster': Lamp(.555,.678,.186,.039,.25,3.3,
                    (((-.84,.46),(.10,.61),(.83,.42)), ((-.69,-.07),(.15,.06),(.64,-.05))),
                    ((.19,-.56),(.62,-.54)), ((-.64,-.58),(-.18,-.56))),
    'Van': Lamp(.680,.650,.065,.111,-.02,4.6,
               (((.65,.67),(.65,-.58)), ((-.58,.52),(.24,.52)), ((-.58,.21),(.25,.21))),
               ((-.50,-.13),(.23,-.13)), ((-.49,-.50),(.23,-.50))),
    'Pickup': Lamp(.663,.654,.084,.103,.08,4.5,
                  (((-.53,.58),(.48,.60),(.67,.37),(.67,-.62)), ((-.57,.30),(.23,.30))),
                  ((-.52,-.09),(.22,-.09)), ((-.51,-.47),(.22,-.47))),
}


def _panel_sampler(objects, axis, sign):
    """Project a trim point onto the fitted stamping on the current body."""
    points, faces = [], []
    for ob in objects:
        start = len(points)
        world = ob.matrix_world
        points.extend(world @ v.co for v in ob.data.vertices)
        faces.extend(tuple(start+i for i in p.vertices) for p in ob.data.polygons)
    if not faces:
        raise ValueError(f'No stamping to fit the trim on axis {axis}')
    tree = BVHTree.FromPolygons(points, faces)
    start = [0.,0.,0.]
    direction = [0.,0.,0.]
    start[axis] = 4.*sign
    direction[axis] = -sign

    def at(lateral, height, proud=0.):
        start[1-axis] = lateral
        start[2] = height
        hit, _, _, _ = tree.ray_cast(start, direction)
        if hit is None:
            raise ValueError(f'Trim outside the stamping at ({lateral:.4f}, {height:.4f})')
        hit[axis] += proud*sign
        return hit

    return at


def _taper(value, power):
    return copysign(abs(value)**power,value)


def _disk(api, name, group, at, mat, *, power=3.8, close=False, near=False, outward=(0.,1.,0.)):
    # Finite rings and a triangulated center avoid a collapsed pole. Winding
    # follows the evaluated stamping rather than assuming a left/right side.
    count = 32
    rings = (.997,.89,.53,.18)
    xy = [(r*_taper(cos(tau*i/count),2./power),r*_taper(sin(tau*i/count),2./power))
          for r in rings for i in range(count)]
    xy.append((0.,0.))
    points = [at(u,v) for u,v in xy]
    faces = [(j*count+i,(j+1)*count+i,(j+1)*count+(i+1)%count,j*count+(i+1)%count)
             for j in range(len(rings)-1) for i in range(count)]
    faces.extend(((len(rings)-1)*count+i,len(points)-1,(len(rings)-1)*count+(i+1)%count)
                 for i in range(count))
    # Base convention: at(u+,v+) is +X,+Z when viewed from behind.
    if (points[0]-points[-1]).cross(points[8]-points[-1]).dot(Vector(outward)) > 0.:
        faces = [f[::-1] for f in faces]
    ob = api.surface(name, group, points, faces, mat, smooth=True,
                     uv=[(.5+.5*u,.5+.5*v) for u,v in xy], near=near)
    ob['relay_lods'] = (1.,.61,.28)
    if close:
        ob['relay_close_only'] = True
    return ob


def _rounded_path(points):
    points = [Vector(p) for p in points]
    clean = [points[0]]
    for prev, corner, nxt in zip(points,points[1:],points[2:]):
        a, b = corner.lerp(prev,.20), corner.lerp(nxt,.20)
        clean.extend(a*(1.-t)**2 + corner*(2.*t*(1.-t)) + b*t*t
                     for t in (0.,.25,.5,.75,1.))
    clean.append(points[-1])
    # Sample long segments so each light guide stays flush on the fascia.
    dense = []
    for a,b in zip(clean,clean[1:]):
        count = max(1,int((b-a).length*6.))
        dense.extend(a.lerp(b,i/count) for i in range(count))
    dense.append(clean[-1])
    return dense


def _light_guide(api, name, group, projected, path, radius, material):
    curve = [projected(*p,.017) for p in _rounded_path(path)]
    ob = api.tube(name,group,curve,radius,material,sides=8)
    ob['relay_lods'] = (1.,.62,.31)
    return curve


def _locator(locator, sampler, curve, radius):
    point = sum(curve, Vector())/len(curve)
    point.y = sampler(point.x,point.z,.036).y
    plus_x = sampler(point.x+.008,point.z)-sampler(point.x-.008,point.z)
    plus_z = sampler(point.x,point.z+.008)-sampler(point.x,point.z-.008)
    right = -plus_x.normalized()
    normal = right.cross(plus_z).normalized()
    up = normal.cross(right).normalized()
    span = max(radius*1.6,max(abs((p-point).dot(right)) for p in curve)*.85)
    height = max(radius*1.2,max(abs((p-point).dot(up)) for p in curve)*.85)
    locator.matrix_world = Matrix(((span*right.x,height*up.x,normal.x,point.x),
                                   (span*right.y,height*up.y,normal.y,point.y),
                                   (span*right.z,height*up.z,normal.z,point.z),
                                   (0.,0.,0.,1.)))


def _assembly(api, style, sample, locators, material, sign):
    style_lamp = LAMPS[style]
    bank = 'pos' if sign > 0 else 'neg'
    housing = 'taillamp_'+bank
    signal = 'signal_rear_'+bank

    def projected(u,v,proud=0.):
        x = sign*(style_lamp.x+style_lamp.width*u)
        z = style_lamp.z+style_lamp.height*(v+u*style_lamp.tilt)
        return sample(x,z,proud)

    for name, scale, depth, finish, close in (
        ('Formed tail combination seal',1.,.002,'Weather seal',False),
        ('Satin black combination lamp carrier',.971,.007,'Optical liner',False),
        ('Recessed lamp aperture surround',.902,.013,'Gritline smoked tail carrier',False),
        ('Rounded clear tail combination lens',.960,.031,'Tail cover',True),
    ):
        def fit(u,v):
            rise = .002*(1.-max(abs(u),abs(v)))
            return projected(scale*u,scale*v,depth+rise)
        _disk(api,style+' '+name,housing,fit,material[finish],power=style_lamp.bevel,close=close)

    running=[]
    for i,path in enumerate(style_lamp.running,1):
        running.extend(_light_guide(api,f'{style} red light guide {i}',housing,projected,path,
                                   .0056 if style in ('Sedan','Roadster') else .0074,material['Tail lens']))
    turn = _light_guide(api,style+' amber light chamber',signal,projected,style_lamp.signal,
                        .006,material['Indicator lens'])
    reverse = _light_guide(api,style+' clear reverse chamber',housing,projected,style_lamp.reverse,
                           .006,material['Reverse lens'])
    _locator(locators['tail/'+bank],sample,running,.008)
    _locator(locators['reverse/'+bank],sample,reverse,.006)
    _locator(locators['rear_signal/'+bank],sample,turn,.006)


def _shaped_sides(scene, api, style, materials):
    """Form the door section without changing arches or sill structure."""
    front = -float(scene['relay_pivot_wheel0'][2])+.397
    rear = -float(scene['relay_pivot_wheel2'][2])-.397
    softness = {'Compact':.019,'Hatchback':.023,'Sedan':.027,'Wagon':.019,
                'Roadster':.031,'Van':.012,'Pickup':.014}[style]
    shells = ('Fair lower body shoulder', 'Pressed door gap', 'Pressed front door seam',
              'Pressed rear passenger door seam', 'Front door shut', 'Rear door shut',
              'Front door reveal','Rear door reveal')
    guards = ('Tapered door impact molding','Recessed line on door molding',
              'Front flexible body protection belt','Rear flexible body protection belt',
              'Fine sedan door rub-strip bright insert','Fine wagon door rub-strip')
    utility = style in ('Van','Pickup','Wagon')

    def sculpt(point):
        x,y,z = point
        progress=min(1.,max(0.,(y-front)/(rear-front)))
        profile=min(1.,max(0.,(z-.25)/.54))
        fade=sin(pi*progress)**2*sin(pi*profile)**2
        shoulder=.013*exp(-((z-.666)/.075)**2)
        draw=softness*exp(-((z-.460)/.114)**2)
        return Vector((x+copysign(1.,x)*(shoulder-draw)*fade,y,z))

    for obj in list(scene.objects):
        if obj.type!='MESH' or obj.get('relay_group')!='body':
            continue
        if obj.name.startswith(guards) and not utility:
            bpy.data.objects.remove(obj,do_unlink=True)
            continue
        is_gap = any(word in obj.name.lower() for word in ('door shut','door seam','door bottom','door gap'))
        if not (obj.name.startswith(shells+guards) or is_gap):
            continue
        matrix=obj.matrix_world.copy()
        inverse=matrix.inverted()
        for vertex in obj.data.vertices:
            point=matrix@vertex.co
            if front < point.y < rear and abs(point.x) > .67:
                vertex.co=inverse@sculpt(point)
        obj.data.update()

    shoulders=[obj for obj in scene.objects if obj.type=='MESH' and
               obj.name.startswith('Fair lower body shoulder')]
    for side in (-1,1):
        sample=_panel_sampler(shoulders,0,side)
        mat=materials['Gritline graphite impact trim' if utility or style=='Roadster' else 'Paint']

        def rocker(u,v):
            rise=sin(pi*u)**.7
            y=front+(.04+.92*u)*(rear-front)
            z=.292+(.015 if style=='Sedan' else .026)*v*(.65+.35*rise)+.011*(1.-rise)
            return sample(y,z,.001+.008*rise*sin(pi*v)**.75)

        api.patch(style+' sculpted lower sill blade','body',rocker,38,5,mat,reverse=side<0)


def _front_seat_door_handles(scene, api, style, material):
    original = [obj for obj in scene.objects if obj.type=='MESH' and
                obj.name.startswith(('Pull handle pocket','Front exterior handle','Rear exterior handle'))]
    shells = [obj for obj in scene.objects if obj.type=='MESH' and
              obj.name.startswith('Fair lower body shoulder')]
    samplers = {side:_panel_sampler(shells,0,side) for side in (-1,1)}
    obsolete = [obj for obj in scene.objects if obj.type=='MESH' and
                obj.name.startswith(('Pull handle pocket','Recessed latch lever','Front exterior handle',
                                     'Rear exterior handle','Front exterior cup','Rear exterior cup',
                                     'Front handle pocket','Rear handle pocket','Front exterior flush grip pocket',
                                     'Rear exterior flush grip pocket'))]
    for old in original:
        corners = [old.matrix_world @ Vector(v) for v in old.bound_box]
        center = sum(corners, Vector())/8.
        side = 1 if center.x > 0. else -1
        width = .088 if style in ('Pickup','Van') else .080
        depth = .007 if style in ('Pickup','Van') else .005
        fit = samplers[side]

        def seal(u,v):
            return fit(center.y+u*width,center.z+.023*v,.0024+.001*(1.-u*u))

        def cap(u,v):
            return fit(center.y+u*width*.90,center.z+.014*v,.004+depth*(.65+.35*(1.-u*u)))

        _disk(api,style+' flush door handle pocket','body',seal,material['Weather seal'],
              outward=(side,0.,0.))
        _disk(api,style+' fitted door grip','body',cap,
              material['Textured trim' if style in ('Pickup','Van','Wagon') else 'Paint'],
              outward=(side,0.,0.))
    for old in obsolete:
        bpy.data.objects.remove(old,do_unlink=True)


def _bumper_trim(scene, api, style, material):
    bumper = bpy.data.objects['Rear impact cover with swept wraparound corners']
    stroke = {'Compact':(.64,.304,.033),'Hatchback':(.73,.316,.040),'Sedan':(.70,.304,.040),
              'Wagon':(.62,.294,.033),'Roadster':(.71,.303,.058),'Van':(.59,.309,.047),
              'Pickup':(.64,.331,.040)}[style]
    width, height, thickness = stroke
    sample = _panel_sampler([bumper],1,1)

    def skirt(u,v):
        cross = 2.*u-1.
        taper = max(0.,1.-cross**4)
        z = height+thickness*(v-.5)*(.64+.36*taper)+.012*cross*cross
        y = .001+.005*sin(pi*u)**.6*sin(pi*v)**.6
        return sample(cross*width,z,y)

    ob = api.patch(style+' fitted bumper valance insert','bumper_rear',skirt,42,6,
                   material['Gritline graphite impact trim'],reverse=True)
    ob['relay_lods'] = (1.,.60,.31)
    if style in ('Compact','Hatchback','Roadster','Pickup','Van'):
        for obj in list(scene.objects):
            if obj.name.startswith('Cross-car rear bumper molding'):
                bpy.data.objects.remove(obj,do_unlink=True)
    if style in ('Pickup','Van'):
        # Grip ribs on the step area, clear of the existing corner reflectors.
        for i in range(13):
            x=-.40+i*.8/12.
            end=[sample(x,.404+step*.007,.005) for step in (0.,1.,2.,3.)]
            api.tube(style+' molded rear bumper step rib','bumper_rear',end,.0018,
                     material['Textured trim'],near=True,sides=5)


def apply(scene, api, style):
    """Replace rear lighting and selected trim without changing hardpoints."""
    if style not in LAMPS:
        raise ValueError(f'Unknown Gritline rear combination style: {style}')
    material = bpy.data.materials
    for name, color, roughness, metallic, transmission in (
        ('Gritline smoked tail carrier',(.028,.019,.023),.24,.15,0.),
        ('Gritline graphite impact trim',(.028,.033,.039),.49,.08,0.),
        ('Tail cover',(.78,.70,.70),.15,0.,.94),
    ):
        if not material.get(name):
            api.material(name,color,roughness,metallic,.28,transmission=transmission)
    old_lights=[obj for obj in scene.objects if obj.type=='MESH' and
                obj.get('relay_group','').startswith(('taillamp_','signal_rear_'))]
    rear_shell=[obj for obj in scene.objects if obj.type=='MESH' and
                obj.name.startswith(('Pressed tailgate with integrated','Fixed rear pickup lamp panel'))]
    # Pickup separates the combination-lamp supports from the removable gate.
    if style=='Pickup':
        rear_shell=[obj for obj in scene.objects if obj.type=='MESH' and
                    obj.name.startswith(('Left fixed pickup tail lamp panel','Right fixed pickup tail lamp panel',
                                         'Removable central pickup tailgate')) and
                    any(mat and mat.name=='Paint' for mat in obj.data.materials)]
    sample=_panel_sampler(rear_shell,1,1)
    locators={obj['relay_optic']:obj for obj in scene.objects if obj.get('relay_optic')}
    for sign in (-1,1):
        _assembly(api,style,sample,locators,material,sign)
    for old in old_lights:
        bpy.data.objects.remove(old,do_unlink=True)
    _shaped_sides(scene,api,style,material)
    _front_seat_door_handles(scene,api,style,material)
    _bumper_trim(scene,api,style,material)
    bpy.context.view_layer.update()
