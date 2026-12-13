"""Build the original Gritline 16 and export its three in-game LODs.

blender -b --factory-startup --python-exit-code 1 --python tools/build_gritline.py -- OUTPUT.glb
Pass an optional second path to save the editable Blender scene too.
"""

from argparse import ArgumentParser
from math import cos, sin, sqrt, tau
from pathlib import Path
import sys
from tempfile import TemporaryDirectory

import bpy
from mathutils import Matrix, Vector
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from export_mustang import png
from export_vehicle import export


RIDE, WHEEL_RADIUS, AXLE, TRACK = .563, .287, 1.245, 1.418
PAINT = (.335, .045, .062)


def material(name, color, roughness, metallic=0, coat=0, transmission=0):
    mat = bpy.data.materials.new(name)
    mat.use_nodes = True
    mat.diffuse_color = (*color, 1)
    shader = mat.node_tree.nodes.get('Principled BSDF')
    shader.inputs['Base Color'].default_value = (*color, 1)
    shader.inputs['Roughness'].default_value = roughness
    shader.inputs['Metallic'].default_value = metallic
    shader.inputs['Coat Weight'].default_value = coat
    shader.inputs['Coat Roughness'].default_value = roughness
    shader.inputs['Transmission Weight'].default_value = transmission
    if transmission:
        mat.diffuse_color = (*color, .25)
    return mat


def texture(mat, folder, name, pixels):
    path = folder / (name + '.png')
    path.write_bytes(png(pixels))
    image = bpy.data.images.load(str(path))
    image.name = name
    image.pack()
    mat.use_nodes = True
    nodes = mat.node_tree.nodes
    node = nodes.new('ShaderNodeTexImage')
    node.image = image
    mat.node_tree.links.new(node.outputs['Color'], nodes.get('Principled BSDF').inputs['Base Color'])


def surface(name, group, points, faces, mat, *, smooth=False, uv=None, near=False):
    mesh = bpy.data.meshes.new(name)
    mesh.from_pydata(points, [], faces)
    mesh.update()
    obj = bpy.data.objects.new(name, mesh)
    bpy.context.collection.objects.link(obj)
    mesh.materials.append(mat)
    obj['relay_group'] = group
    if near:
        obj['relay_near_only'] = True
    for face in mesh.polygons:
        face.use_smooth = smooth
    if uv is not None:
        layer = mesh.uv_layers.new()
        for loop in mesh.loops:
            layer.data[loop.index].uv = uv[loop.vertex_index]
    return obj


def patch(name, group, shape, nx, ny, mat, *, reverse=False, near=False, repeat=(1, 1)):
    points = [shape(i/nx, j/ny) for j in range(ny+1) for i in range(nx+1)]
    uv = [(i/nx*repeat[0], j/ny*repeat[1]) for j in range(ny+1) for i in range(nx+1)]
    faces = []
    for j in range(ny):
        for i in range(nx):
            at = j*(nx+1) + i
            face = (at, at+1, at+nx+2, at+nx+1)
            faces.append(face[::-1] if reverse else face)
    return surface(name, group, points, faces, mat, smooth=True, uv=uv, near=near)


def block(name, group, center, size, mat, *, radius=.008, angle=0, near=False):
    x, y, z = (m*.5 for m in size)
    points = [(-x,-y,-z),(x,-y,-z),(x,y,-z),(-x,y,-z),
              (-x,-y,z),(x,-y,z),(x,y,z),(-x,y,z)]
    faces = [(3,2,1,0),(4,5,6,7),(0,1,5,4),(1,2,6,5),(2,3,7,6),(3,0,4,7)]
    uv = [(p[0]*22+p[1]*9, p[2]*24+p[1]*17) for p in points]
    obj = surface(name, group, points, faces, mat, uv=uv, near=near)
    obj.location = center
    obj.rotation_euler.x = angle
    if radius:
        bevel = obj.modifiers.new('Pressed edge radius', 'BEVEL')
        bevel.width = radius
        bevel.segments = 2
        bevel.harden_normals = True
        normal = obj.modifiers.new('Panel normals', 'WEIGHTED_NORMAL')
        normal.keep_sharp = True
    return obj


def tube(name, group, points, radius, mat, *, loop=False, near=False, sides=8):
    points = list(map(Vector, points))
    count = len(points)
    vertices = []
    for i, point in enumerate(points):
        prev = (i-1)%count if loop else max(0, i-1)
        nxt = (i+1)%count if loop else min(i+1, count-1)
        axis = (points[nxt]-points[prev]).normalized()
        up = Vector((0,0,1)) if abs(axis.z)<.88 else Vector((0,1,0))
        local_x = axis.cross(up).normalized()
        local_y = axis.cross(local_x)
        vertices.extend(point+radius*(cos(tau*k/sides)*local_x+sin(tau*k/sides)*local_y) for k in range(sides))
    faces = [(i*sides+k, i*sides+(k+1)%sides, ((i+1)%count)*sides+(k+1)%sides, ((i+1)%count)*sides+k)
             for i in range(count if loop else count-1) for k in range(sides)]
    if not loop:
        faces.extend((tuple(reversed(range(sides))), tuple(range((count-1)*sides,count*sides))))
    return surface(name, group, vertices, faces, mat, smooth=True, near=near)


def ring(name, group, hub, profile, mat, *, segments=48, close=True):
    # Profile pairs are offsets on the axle and distances from it.
    x, y, z = hub
    vertices = [(x+offset,y+radius*cos(tau*i/segments),z+radius*sin(tau*i/segments))
                for offset, radius in profile for i in range(segments)]
    rows = len(profile)
    faces = [(row*segments+i,row*segments+(i+1)%segments,((row+1)%rows)*segments+(i+1)%segments,
              ((row+1)%rows)*segments+i)
             for row in range(rows if close else rows-1) for i in range(segments)]
    if close and sum(x0*r1-x1*r0 for (x0,r0),(x1,r1) in zip(profile,profile[1:]+profile[:1]))>0:
        faces = [face[::-1] for face in faces]
    return surface(name, group, vertices, faces, mat, smooth=True)


def interp(keys, value):
    for (a, low), (b, high) in zip(keys, keys[1:]):
        if a <= value <= b:
            pos = (value-a)/(b-a)
            return low+(high-low)*pos
    return keys[0][1] if value < keys[0][0] else keys[-1][1]


def width(station):
    return interp(((-2,.69),(-1.85,.78),(-1.43,.832),(-.94,.828),(-.64,.81),(.77,.819),
                   (1.09,.84),(1.43,.831),(1.77,.793),(2,.722)), station)


def belt(station):
    return interp(((-2,.727),(-1.76,.802),(-1.12,.813),(-.42,.805),(.32,.793),
                   (.87,.779),(1.14,.757),(1.53,.729),(2,.654)), station)


def sill(station):
    return .233+.036*max(0,(abs(station)-1.64)/.36)


def arch(station):
    offset = abs(abs(station)-AXLE)
    opening = .326
    rise = WHEEL_RADIUS+sqrt(max(0,opening*opening-offset*offset)) if offset < opening else 0
    return max(sill(station), rise)


def side(station, height, sign, offset=0):
    span = max(.01,belt(station)-arch(station))
    t = min(1,max(0,(height-arch(station))/span))
    crown = .018*(1-t*t)-.023*(1-t)**3
    dent = .022*max(0,1-((station+.22)/.42)**2-((height-.47)/.165)**2)**2 if sign<0 else 0
    return (sign*(width(station)+crown-dent+offset),-station,height)


def lower_body(m):
    for sign in (-1,1):
        # Break only at the two fender joins, where sheet metal actually changes.
        for start,end in ((-2,-.81),(-.81,.81),(.81,2)):
            paint = m['primer'] if start==.81 and sign<0 else m['paint']
            def panel(u,v):
                at = start+(end-start)*u
                return side(at,arch(at)+(belt(at)-arch(at))*v,sign)
            side_panel=patch('Fair lower body shoulder','body',panel,52,10,paint,reverse=sign>0)
            side_panel['relay_lods']=(1.,.70,.47)
        for station in (-AXLE,AXLE):
            edge = [station+.328*cos(tau*i/64) for i in range(33)]
            tube('Blackened rolled arch lip','body',[side(s,arch(s)+.006,sign,.002) for s in edge],.008,m['trim'])
            def wheelhouse(u,v):
                at = station+.331*(2*u-1)
                x,y,z = side(at,arch(at),sign)
                return (x-sign*.19*v,y,z-.016*v)
            patch('Wheel opening return','body',wheelhouse,32,2,m['under'],reverse=sign<0)
        tube('Molded door rub strip','body',[side(s,.491,sign,.006) for s in (-.77,-.32,.22,.71)],.023,m['trim'])
        door = [(-.72,.80),(-.72,.63),(-.689,.46),(-.61,.305),(-.52,.288),(.46,.29),
                (.55,.32),(.655,.49),(.767,.68),(.79,.779)]
        tube('Stamped door gap','body',[side(s,z,sign,.005) for s,z in door],.0042,m['gasket'])
        x,y,z = side(-.59,.671,sign,.018)
        block('Pull handle pocket','body',(x,y,z),(.031,.158,.062),m['gasket'],radius=.012)
        block('Recessed latch lever','body',(x+sign*.012,y-.006,z+.008),(.023,.107,.026),m['trim'])
        sign_name = 'pos' if sign>0 else 'neg'
        x,y,z = side(.783,.794,sign,.017)
        block('Mirror stalk','mirror_'+sign_name,(x+sign*.026,y,z+.012),(.117,.075,.035),m['trim'])
        block('Manual mirror shell','mirror_'+sign_name,(x+sign*.093,y+.027,z+.055),(.172,.159,.094),m['trim'],radius=.026)
        block('Mirror glass','mirror_'+sign_name,(x+sign*.099,y+.113,z+.058),(.128,.009,.061),m['silver'],radius=.003)
        if sign>0:
            lip = [side(-1.71+.077*cos(tau*i/40),.688+.068*sin(tau*i/40),sign,.004) for i in range(40)]
            tube('Fuel filler lid seam','body',lip,.0035,m['gasket'],loop=True,near=True)
    block('Floor pan','body',(0,.07,.247),(1.41,3.54,.063),m['under'])
    for side_sign in (-1,1):
        block('Pressed sill reinforcement','body',(side_sign*.701,.01,.217),(.135,1.661,.112),m['under'],radius=.017)
    tube('Small-bore exhaust','body',[(-.10,-.97,.176),(-.13,-.31,.172),(.21,.60,.179),(.41,1.43,.202),(.535,1.97,.29)],.024,m['exhaust'])
    block('Oxidized muffler','body',(.405,1.54,.225),(.238,.38,.108),m['exhaust'],radius=.041)
    tube('Rolled single tailpipe','exhaust',[(.535,1.92,.293),(.598,2.025,.288)],.032,m['exhaust'])
    block('Engine oil pan behind the fascia','engine_bay',(0,-1.15,.501),(.81,.66,.29),m['under'],radius=.039)
    block('Valve cover','engine_bay',(0,-1.19,.67),(.675,.344,.074),m['exhaust'],radius=.015)
    for x in (-.237,-.079,.079,.237):
        tube('Ignition lead','engine_bay',[(x,-1.08,.712),(x+.015,-1.13,.732),(x+.047,-1.29,.706)],.009,m['trim'],near=True)


def exterior_panels(m):
    def top(at, k):
        x = k*(width(at)-.003)
        z = belt(at)+.039*(1-k*k)
        return x,-at,z
    patch('Separate hood pressing','hood_trim',lambda u,v:top(.932+1.068*v,2*u-1),24,24,m['paint'],reverse=True)
    tube('Cowl-to-hood panel reveal','body',[top(.940,2*i/32-1) for i in range(33)],.005,m['gasket'])
    for sign in (-1,1):
        tube('Bonnet side shut line','body',[top(.953+i*.99/27,sign*.91) for i in range(28)],.0035,m['gasket'])
    patch('Raked tailgate steel','rear_deck',lambda u,v:((2*u-1)*.745,-(-1.970-.017*v),.777-.331*v),
          20,14,m['paint'])
    tube('Tailgate seal at bumper','body',[((2*i/32-1)*.744,1.994,.450) for i in range(33)],.005,m['gasket'])
    patch('Nose behind optical modules','body',lambda u,v:((2*u-1)*.719,-1.975,.42+.233*v),
          20,10,m['paint'])
    block('Small upper cooling intake','body',(0,-1.993,.571),(.549,.048,.095),m['intake'],radius=.020)
    for z in (.554,.578,.602):
        block('Grille louvre','body',(0,-2.015,z),(.492,.017,.007),m['trim'],radius=.002)
    block('Front textured bumper cover','bumper_front',(0,-1.924,.351),(1.59,.165,.222),m['trim'],radius=.059)
    block('Front lower radiator opening','bumper_front',(0,-2.010,.332),(.729,.021,.111),m['intake'],radius=.022)
    for k in range(12):
        block('Radiator upright','bumper_front',(.060*(k-5.5),-2.021,.329),(.009,.010,.087),m['darksteel'],radius=0)
    block('Rear textured bumper cover','bumper_rear',(0,1.925,.354),(1.591,.155,.216),m['trim'],radius=.056)
    for at,sign in ((-2.009,-1),(2.005,1)):
        group='bumper_front' if sign<0 else 'rear_deck'
        z=.434 if sign<0 else .569
        block('Plate bracket',group,(0,at,z),(.313,.021,.096),m['gasket'],radius=.005)
        block('Unbranded old plate',group,(0,at+sign*.014,z),(.287,.012,.079),m['plate'],radius=.004)
        for x in (-.119,.119):
            block('Plate screw',group,(x,at+sign*.022,z+.027),(.009,.005,.009),m['exhaust'],radius=.001,near=True)
    block('Boot release handle','rear_deck',(0,2.006,.693),(.211,.018,.026),m['trim'],radius=.005)
    for k in range(10):
        s=-.50+.031*k
        height=.395+.010*sin(k*2.7)
        curve=[side(s+.021*i,height+.003*i,-1,.003) for i in range(4)]
        tube('Door scrape through paint','body',curve,.0011+(k%3)*.0004,m['scuff'],near=True,sides=5)
    for k in range(8):
        x=.55+.018*k
        z=.343+.013*sin(k*1.7)
        tube('Parking scrape on bumper','bumper_front',[(x,-2.000,z),(x+.024,-2.003,z+.0017)],.0019,m['scuff'],near=True,sides=5)


def greenhouse(m):
    def windshield(u,v):
        k=2*u-1
        return (k*(.744-.106*v),-(.908-.405*v-.055*k*k),.778+.582*v+.014*(1-k*k)*v)
    def backlight(u,v):
        k=2*u-1
        return (k*(.719-.098*v),1.840-.258*v-.061*k*k,.786+.564*v+.015*(1-k*k)*v)
    def profile(u,v,sign):
        station=-1.783+2.636*u
        topStation=-1.522+1.979*u
        z=.799+v*(.544+.037*sin(u*3.14159))
        x=.757-.121*v+.009*sin(u*3.14159)
        return sign*x,-(station+(topStation-station)*v),z
    for label,group,shape,rev in (('Laminated windshield','windshield',windshield,False),
                                  ('Rear hatch glass','window_rear',backlight,True)):
        patch(label,group,shape,24,16,m['glass'],reverse=rev)
        corners = ([(i/22,0) for i in range(22)]+[(1,i/22) for i in range(22)]+
                   [(1-i/22,1) for i in range(22)]+[(0,1-i/22) for i in range(22)])
        tube(label+' rubber gasket','body',[shape(u,v) for u,v in corners],.020,m['gasket'],loop=True)
    for sign in (-1,1):
        def shoulder(u,v):
            at=-1.783+2.636*u
            glass_height=.799
            paint_height=belt(at)
            x=.757+(width(at)-.757)*v
            z=glass_height+(paint_height-glass_height)*v+.010*sin(v*3.14159)
            return sign*x,-at,z
        patch('Continuous painted belt shoulder','body',shoulder,28,5,m['paint'],reverse=sign<0)
        for a,b in ((.04,.245),(.26,.538),(.556,.955)):
            def pane(u,v):
                return profile(a+(b-a)*u,v,sign)
            bank='pos' if sign>0 else 'neg'
            patch('Side glazing','window_side_'+bank,pane,10,8,m['glass'],reverse=sign>0)
            outline=[pane(0,0),pane(1,0),pane(1,1),pane(0,1)]
            tube('Side glass weatherstrips','body',outline,.016,m['gasket'],loop=True)
        for u in (.12,.25,.548,.976):
            tube('Painted roof pillar','body',[profile(u,v,sign) for v in (0,.25,.63,1)],.036,m['paint'])
    def roof(u,v):
        k=2*u-1
        return (.638*k,-(-1.61+2.115*v),1.357+(1-k*k)*(.043+.035*sin(3.14159*v)))
    patch('Raised hatchback roof crown','body',roof,24,24,m['paint'],reverse=True)
    for x in (-.324,.286):
        end=windshield((x+.744)/1.488,.09)
        tube('Wiper arm and blade','body',[(x,-.878,.784),(end[0]+.087,end[1]-.015,end[2]+.025)],.007,m['trim'],near=True)
        tube('Windshield wiper edge','body',[(end[0]-.077,end[1]-.029,end[2]+.020),
                                           (end[0]+.269,end[1]-.009,end[2]+.031)],.008,m['gasket'],near=True)
    tube('Rear heated window wiper','rear_deck',[(.19,1.856,.809),(-.15,1.815,.965)],.009,m['trim'],near=True)
    for i in range(5):
        v=.15+.12*i
        tube('Rear window defogger wire','window_rear',[backlight(u,v) for u in np.linspace(.075,.925,14)],.0011,m['grid'],near=True,sides=5)
    tube('Flexible radio aerial','body',[(-.43,1.43,1.363),(-.43,1.52,1.465),(-.48,1.67,1.658)],.004,m['trim'],near=True)


def lamps(m):
    def locator(kind, sign, center, spread, front):
        bank='pos' if sign>0 else 'neg'
        obj=bpy.data.objects.new('Fitted '+kind+' '+bank,None)
        bpy.context.collection.objects.link(obj)
        obj['relay_optic']=kind+'/'+bank
        x,y,z=center
        direction=1 if front else -1
        w,h=spread
        obj.matrix_world=Matrix(((direction*w,0,0,x),(0,0,-direction,y),(0,h,0,z),(0,0,0,1)))
    for sign in (-1,1):
        bank='pos' if sign>0 else 'neg'
        front='headlamp_'+bank
        rear='taillamp_'+bank
        block('Inset headlight bezel',front,(sign*.508,-1.956,.584),(.464,.080,.161),m['gasket'],radius=.015)
        block('Headlamp opaque liner',front,(sign*.511,-1.976,.584),(.441,.022,.142),m['liner'],radius=.011)
        block('Bright halogen reflector',front,(sign*.441,-1.992,.584),(.277,.013,.121),m['projector'],radius=.012)
        block('Fluted polycarbonate cover',front,(sign*.441,-2.002,.584),(.291,.014,.134),m['head'],radius=.010)
        for i in range(8):
            x=sign*(.323+.032*i)
            block('Shaped headlight prism',front,(x,-2.008,.585),(.003,.005,.101),m['head'],radius=.001,near=True)
        block('Amber front indicator','signal_front_'+bank,(sign*.675,-2.001,.582),(.112,.018,.133),m['indicator'],radius=.009)
        block('Tail lamp perimeter',rear,(sign*.607,1.953,.657),(.283,.091,.231),m['gasket'],radius=.016)
        block('Taillamp opaque liner',rear,(sign*.607,1.994,.657),(.263,.012,.211),m['liner'],radius=.012)
        block('Red rear running lens',rear,(sign*.605,2.006,.711),(.252,.017,.088),m['tail'],radius=.008)
        block('Rear reverse window',rear,(sign*.605,2.005,.597),(.251,.017,.050),m['reverse'],radius=.007)
        block('Amber rear indicator','signal_rear_'+bank,(sign*.605,2.008,.639),(.253,.017,.034),m['indicator'],radius=.006)
        locator('head',sign,(sign*.444,-2.013,.584),(.118,.053),True)
        locator('front_signal',sign,(sign*.675,-2.012,.582),(.044,.054),True)
        locator('tail',sign,(sign*.605,2.017,.710),(.105,.035),False)
        locator('reverse',sign,(sign*.605,2.016,.598),(.100,.020),False)
        locator('rear_signal',sign,(sign*.605,2.019,.640),(.100,.014),False)


def wheels(m):
    for i in range(4):
        sign=-1 if i%2==0 else 1
        station=AXLE if i<2 else -AXLE
        hub=(sign*.5*TRACK,-station,WHEEL_RADIUS)
        bpy.context.scene[f'relay_pivot_wheel{i}']=(hub[0],hub[2],station)
        bpy.context.scene[f'relay_pivot_brake{i}']=(hub[0],hub[2],station)
        group='wheel'+str(i)
        tire=[(-.089,.179),(-.093,.218),(-.089,.253),(-.079,.274),(-.065,.283),(-.044,.287),
              (-.038,.283),(-.033,.283),(-.030,.287),(-.013,.287),(-.010,.283),(-.007,.283),
              (-.004,.287),(.020,.287),(.024,.282),(.028,.282),(.031,.287),(.048,.287),
              (.070,.279),(.084,.264),(.092,.239),(.093,.218),(.089,.179)]
        ring('Shouldered road tire with cut grooves',group,hub,tire,m['tire'],segments=64)
        ring('Pressed steel rim outer flange',group,hub,[(sign*x,r) for x,r in
             ((.075,.175),(.086,.181),(.092,.185),(.095,.186),(.098,.179),(.098,.171),(.084,.171))],m['steel'])
        ring('Painted steel barrel',group,hub,[(-.078,.174),(.079,.174),(.079,.181),(-.078,.181)],m['darksteel'])
        ring('Inset hub and dish',group,hub,[(sign*x,r) for x,r in
             ((.069,.003),(.079,.040),(.069,.085),(.063,.107),(.054,.115),(.041,.107),(.051,.003))],m['steel'])
        for j in range(12):
            def bridge(u,v):
                angle=tau*(j+.63*u)/12
                radius=.103+.070*v
                x=hub[0]+sign*(.066+.026*v)
                return x,hub[1]+radius*cos(angle),hub[2]+radius*sin(angle)
            patch('Ventilated wheel disc spoke',group,bridge,3,2,m['cap'] if i==3 else m['steel'],reverse=sign<0)
        for j in range(4):
            angle=tau*(j+.5)/4
            lug=(hub[0]+sign*.089,hub[1]+.045*cos(angle),hub[2]+.045*sin(angle))
            ring('Exposed hex wheel nut',group,lug,[(-.008,.002),(-.008,.011),(.009,.011),(.009,.002)],m['lug'],segments=6)
        if i==3:
            ring('Mismatched silver replacement hubcap',group,hub,[(.087,.002),(.094,.042),(.090,.076),(.082,.092),(.076,.097),(.071,.085),(.078,.002)],m['cap'])
        disk=(hub[0]-sign*.046,hub[1],hub[2])
        radius=.124 if i<2 else .111
        ring('Disc or drum behind the rim','brake'+str(i),disk,[(-.015,.002),(-.015,radius),(.015,radius),(.015,.002)],m['rotor'])
        if i<2:
            block('Front floating caliper','brake'+str(i),(disk[0],disk[1]-.051,disk[2]+.087),(.061,.079,.075),m['exhaust'],radius=.014)


def cabin(m):
    block('Quiet gray cabin floor','cabin',(0,.188,.359),(1.418,2.588,.066),m['carpet'])
    block('Low center tunnel','cabin',(0,.24,.455),(.229,1.789,.146),m['dash'],radius=.051)
    block('Molded one-piece stock dashboard','cabin',(0,-.66,.787),(1.435,.448,.184),m['dash'],radius=.057)
    block('Upper instrument brow','cabin',(-.361,-.703,.900),(.438,.271,.104),m['dash'],radius=.041)
    block('Black gauge pod','cabin',(-.367,-.545,.860),(.314,.040,.093),m['gasket'],radius=.018)
    for sign in (-1,1):
        x=sign*.377
        block('Fabric seat cushion','cabin',(x,.142,.550),(.493,.563,.136),m['cloth'],radius=.057)
        block('Upholstered seat back','cabin',(x,.333,.821),(.435,.143,.536),m['cloth'],radius=.061,angle=.166)
        block('Cloth headrest','cabin',(x,.37,1.130),(.309,.145,.143),m['cloth'],radius=.033)
        block('Door card with window crank','cabin',(sign*.713,.08,.605),(.115,1.654,.393),m['dash'],radius=.033)
        block('Molded armrest','cabin',(sign*.647,.075,.638),(.132,.451,.055),m['under'],radius=.022)
        tube('Manual window winding lever','cabin',[(sign*.640,-.364,.674),(sign*.606,-.355,.617)],.012,m['exhaust'],near=True)
        tube('Seat belt webbing','cabin',[(sign*.689,.42,1.176),(sign*.685,.389,.973),
                                        (sign*.556,.413,.567),(sign*.226,.238,.502)],.013,m['belt'],near=True)
        block('Seat-belt release','cabin',(sign*.161,.193,.500),(.055,.105,.052),m['indicator'],radius=.011,near=True)
    block('Rear cloth bench cushion','cabin',(0,1.038,.527),(1.323,.545,.141),m['cloth'],radius=.054)
    block('Folding rear seatback','cabin',(0,1.344,.723),(1.318,.181,.482),m['cloth'],radius=.052,angle=.11)
    block('Parcel shelf','cabin',(0,1.628,.757),(1.333,.527,.053),m['carpet'],radius=.012)
    block('Plastic glove box cover','cabin',(.410,-.435,.758),(.478,.034,.126),m['dash'],radius=.014)
    block('Factory radio cassette slot','cabin',(0,-.423,.763),(.235,.035,.092),m['gasket'],radius=.007)
    block('Faded radio display','cabin',(.038,-.404,.783),(.098,.004,.018),m['display'],radius=.002)
    for k in range(5):
        block('Weathered HVAC button','cabin',((k-2)*.039,-.403,.745),(.032,.009,.017),m['dash'],radius=.003,near=True)
    tube('Manual gear lever','cabin',[(.02,-.096,.494),(.03,-.076,.665),(.03,-.069,.718)],.017,m['exhaust'])
    block('Worn shift knob','cabin',(.03,-.069,.719),(.074,.073,.059),m['gasket'],radius=.019)
    for i,x in enumerate((-.492,-.365,-.256)):
        block('Rubber pedal '+str(i),'cabin',(x,-.655,.461+i*.012),(.055,.035,.062),m['trim'],radius=.005,angle=-.31)
    pivot=(-.382,-.387,.831)
    bpy.context.scene['relay_pivot_steering']=(pivot[0],pivot[2],-pivot[1])
    wheel = [(pivot[0]+.162*cos(tau*i/48),pivot[1]-.071*sin(tau*i/48),pivot[2]+.155*sin(tau*i/48)) for i in range(48)]
    tube('Three-spoke wheel with worn rim','steering',wheel,.018,m['steering'],loop=True,sides=10)
    for i in range(3):
        angle=tau*(i+.884)/3
        tube('Round steering spoke','steering',[pivot,(pivot[0]+.137*cos(angle),pivot[1]-.058*sin(angle),
                                                      pivot[2]+.132*sin(angle))],.020,m['dash'])
    block('Steering horn center','steering',pivot,(.138,.064,.109),m['dash'],radius=.025)
    for x in (-.442,-.305):
        center=(x,-.521,.864)
        gauge = [(x+.040*cos(tau*i/28),center[1],.864+.040*sin(tau*i/28)) for i in range(28)]
        tube('Stamped instrument bezel','cabin',gauge,.005,m['exhaust'],loop=True,near=True)
        for i in range(9):
            angle=tau*(.09+.08*i)
            tick=[(x+r*cos(angle),center[1]+.003,.864+r*sin(angle)) for r in (.027,.034)]
            tube('Analog instrument tick','cabin',tick,.0018,m['plate'],near=True,sides=5)
        tube('Analog instrument pointer','cabin',[center,(x+.012,center[1]+.006,.894)],.0024,m['tail'],near=True)
    block('Interior day-night mirror','cabin',(0,-.694,1.260),(.207,.032,.066),m['silver'],radius=.008)


def custom_finishes(folder):
    mats = {
        'paint': material('Paint', PAINT,.535,.12,.17),
        'primer': material('Repair primer',(.232,.230,.220),.865,.035),
        'under': material('Undertray',(.033,.035,.034),.86,.04),
        'trim': material('Textured trim',(.034,.036,.034),.71,.02),
        'steering': material('Steering rim',(.045,.044,.040),.71),
        'gasket': material('Weather seal',(.015,.016,.016),.84),
        'scuff': material('Oxidation edge',(.31,.28,.234),.83,.08),
        'glass': material('Window',(.63,.71,.67),.112,transmission=.90),
        'plate': material('Plate',(.57,.53,.42),.63),
        'exhaust': material('Aged exhaust steel',(.182,.147,.117),.68,.56),
        'silver': material('Desilvered mirror',(.39,.405,.395),.275,.80),
        'grid': material('Window heater trace',(.37,.22,.077),.85,.18),
        'intake': material('Grille inlet',(.019,.024,.021),.82,.06),
        'liner': material('Optical liner',(.070,.073,.068),.58,.16),
        'projector': material('Head projector',(.432,.42,.351),.24,.66),
        'head': material('Head cover',(.78,.718,.561),.245,transmission=.83),
        'tail': material('Tail lens',(.36,.022,.019),.31),
        'reverse': material('Reverse lens',(.523,.461,.340),.42),
        'indicator': material('Indicator lens',(.73,.257,.027),.35),
        'tire': material('Tire',(.038,.037,.034),.87),
        'steel': material('Wheel spokes',(.133,.138,.133),.61,.61),
        'darksteel': material('Wheel barrels',(.061,.060,.055),.68,.52),
        'lug': material('Steel wheel fastener',(.29,.25,.179),.56,.68),
        'cap': material('Replacement hubcap',(.435,.425,.385),.53,.27),
        'rotor': material('Brake steel',(.41,.37,.31),.48,.67),
        'carpet': material('Cabin carpet',(.042,.037,.032),.94),
        'dash': material('Soft dash',(.051,.060,.059),.77,.03),
        'cloth': material('Seat cloth',(.137,.133,.107),.84),
        'belt': material('Woven belt',(.07,.057,.044),.81),
        'display': material('Green radio display',(.24,.34,.14),.61),
    }
    rng=np.random.default_rng(16)
    y,x=np.mgrid[0:256,0:256]/255.
    fade=.83+.072*np.sin(x*11+y*9)+.094*np.cos(y*18+x*5)+.026*rng.normal(size=x.shape)
    chips=(rng.random(x.shape)<.010) & ((y>.69) | (x>.83))
    fade=np.clip(fade,0.64,.999)
    fade[chips]=.52
    texture(mats['paint'],folder,'Gritline paint wear',np.uint8(255*np.repeat(fade[...,None],3,axis=2)))
    weave=.46+.057*np.sin(x*256*3.14159)*np.sin(y*256*3.14159)
    wear=.16+.045*np.sin(y*21+x*19)+.042*rng.normal(size=x.shape)
    cloth=np.clip((weave+wear)[...,None]*np.array([.78,.74,.61])*255,0,255)
    texture(mats['cloth'],folder,'Gritline cabin cloth',cloth.astype(np.uint8))
    return mats


def main():
    parser=ArgumentParser(description=__doc__)
    parser.add_argument('glb', type=Path)
    parser.add_argument('blend', type=Path, nargs='?')
    args=parser.parse_args(sys.argv[sys.argv.index('--')+1:])
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene=bpy.context.scene
    scene.name='Gritline 16 / high-mileage 1.6'
    scene['relay_ride']=RIDE
    scene['model']='Gritline 16'
    with TemporaryDirectory(prefix='gritline-surfaces-') as tmp:
        m=custom_finishes(Path(tmp))
        lower_body(m)
        exterior_panels(m)
        greenhouse(m)
        lamps(m)
        wheels(m)
        cabin(m)
        bpy.context.view_layer.update()
        if args.blend:
            bpy.ops.wm.save_as_mainfile(filepath=str(args.blend.resolve()),compress=False)
        export(args.glb.resolve())


if __name__=='__main__':
    main()
