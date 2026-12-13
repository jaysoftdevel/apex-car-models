"""Build the original Gritline 16 and export its three in-game LODs.

blender -b --factory-startup --python-exit-code 1 --python tools/build_gritline.py -- OUTPUT.glb
Pass an optional second path to save the editable Blender scene too.
"""

from argparse import ArgumentParser
from math import cos, exp, sin, sqrt, tau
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
FASCIA_JOIN = 1.79
COWL = .90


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


def tube(name, group, points, radius, mat, *, loop=False, near=False, sides=6):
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


def ring(name, group, hub, profile, mat, *, segments=48, close=True, tread=None, longitudinal=False):
    # Profile pairs are offsets on the axle and distances from it.
    x, y, z = hub
    vertices = []
    for offset, radius in profile:
        for i in range(segments):
            angle=tau*i/segments
            cut=tread(offset,radius,i/segments) if tread else 0
            across=(radius-cut)*cos(angle)
            height=(radius-cut)*sin(angle)
            vertices.append((x-across,y+offset,z+height) if longitudinal else (x+offset,y+across,z+height))
    rows = len(profile)
    faces = [(row*segments+i,row*segments+(i+1)%segments,((row+1)%rows)*segments+(i+1)%segments,
              ((row+1)%rows)*segments+i)
             for row in range(rows if close else rows-1) for i in range(segments)]
    if close and sum(x0*r1-x1*r0 for (x0,r0),(x1,r1) in zip(profile,profile[1:]+profile[:1]))>0:
        faces = [face[::-1] for face in faces]
    return surface(name, group, vertices, faces, mat, smooth=True)


def profile_spline(keys):
    slopes = [(b[1]-a[1])/(b[0]-a[0]) for a,b in zip(keys,keys[1:])]
    tangents = [slopes[0]]
    for left,right in zip(slopes,slopes[1:]):
        tangents.append(2*left*right/(left+right) if left*right>0 else 0)
    tangents.append(slopes[-1])
    return tuple((a,b,m,n) for a,b,m,n in zip(keys,keys[1:],tangents,tangents[1:]))


def interp(segments, value):
    for (a, low), (b, high), m, n in segments:
        if a <= value <= b:
            span=b-a
            t=(value-a)/span
            t2,t3=t*t,t*t*t
            return (2*t3-3*t2+1)*low+(t3-2*t2+t)*span*m+(-2*t3+3*t2)*high+(t3-t2)*span*n
    return segments[0][0][1] if value < segments[0][0][0] else segments[-1][1][1]


WIDTH_PROFILE = profile_spline(((-2,.707),(-1.79,.786),(-1.46,.825),(-1.17,.828),(-.74,.812),
                                (0,.809),(.73,.815),(1.095,.835),(1.38,.829),(1.62,.813),(1.79,.779),(2,.715)))
BELT_PROFILE = profile_spline(((-2,.754),(-1.79,.782),(-1.05,.805),(-.17,.800),(.60,.790),
                               (.89,.778),(1.12,.773),(1.43,.754),(1.79,.718),(2,.681)))
ARCH_BLEND = profile_spline(((.305,.4049152),(.321,.338),(.329,.264),(.339,.231),(.349,.231)))


def width(station):
    return interp(WIDTH_PROFILE,station)


def belt(station):
    return interp(BELT_PROFILE,station)


def sill(station):
    return .231+.032*max(0,(abs(station)-1.62)/.38)**2


def arch(station):
    offset = abs(abs(station)-AXLE)
    if offset<=.305:
        return WHEEL_RADIUS+sqrt(.327*.327-offset*offset)
    return interp(ARCH_BLEND,offset) if offset<.339 else sill(station)


def side(station, height, sign, offset=0):
    t = min(1,max(0,(height-sill(station))/(belt(station)-sill(station))))
    crown = .019*sin(3.14159*t)-.055*(1-t)**3
    wheel_delta=abs(station)-AXLE
    radial=sqrt(wheel_delta*wheel_delta+(height-WHEEL_RADIUS)**2)
    flare=.013*exp(-((radial-.335)/.060)**2)*4*t*(1-t)
    dent = .014*max(0,1-((station+.23)/.33)**2-((height-.49)/.135)**2)**2 if sign<0 else 0
    return (sign*(width(station)+crown+flare-dent+offset),-station,height)


def fascia_station(side_sign, cross):
    across=min(1.,abs(cross))
    end=2.012 if side_sign>0 else 2.020
    return side_sign*(end-(end-FASCIA_JOIN)*(.32*across**2+.68*across**5))


def fascia_point(side_sign,cross,height, offset=0.):
    along=fascia_station(side_sign,cross)+side_sign*offset*max(0.,1-cross*cross)
    edge=side(side_sign*FASCIA_JOIN,height,1.)[0]
    return cross*edge,-along,height


def lower_body(m):
    for sign in (-1,1):
        # Break only at the two fender joins, where sheet metal actually changes.
        for start,end in ((-FASCIA_JOIN,-.81),(-.81,.81),(.81,FASCIA_JOIN)):
            paint = m['primer'] if start==.81 and sign<0 else m['paint']
            def panel(u,v):
                at = start+(end-start)*u
                return side(at,arch(at)+(belt(at)-arch(at))*v,sign)
            fender=start in (-FASCIA_JOIN,.81)
            side_panel=patch('Fair lower body shoulder','body',panel,88 if fender else 48,10,paint,reverse=sign>0)
            side_panel['relay_lods']=(1.,.70,.47)
        for station in (-AXLE,AXLE):
            edge = [station+.335*cos(tau*i/100) for i in range(51)]
            lip_paint=m['primer'] if station>0 and sign<0 else m['paint']
            tube('Rolled wheel arch lip','body',[side(s,arch(s)+.006,sign,-.002) for s in edge],.006,lip_paint)
            def wheelhouse(u,v):
                at = station+.336*cos(3.14159265*u)
                x,y,z = side(at,arch(at),sign)
                return (x-sign*.171*v,y,z-.010*sin(3.14159*v))
            patch('Wheel opening folded return','body',wheelhouse,48,3,m['under'],reverse=sign<0)
            patch('Dark rubber lined inner wheelhouse','body',lambda u,v:(
                sign*(.662-.100*v),-station+.311*cos(3.14159*u),WHEEL_RADIUS+.326*sin(3.14159*u)),
                32,2,m['liner'],reverse=sign<0)
        tube('Molded door rub strip','body',[side(-.772+1.50*i/28,.481,sign,.004) for i in range(29)],.015,m['trim'])
        door = [(-.714,.796),(-.710,.633),(-.675,.455),(-.630,.331),(-.565,.304),(.421,.304),
                (.580,.327),(.669,.499),(.751,.667),(.779,.781)]
        long=profile_spline(((0,-.714),(1,-.710),(2,-.675),(3,-.630),(4,-.565),(5,.421),
                             (6,.580),(7,.669),(8,.751),(9,.779)))
        high=profile_spline(tuple((i,point[1]) for i,point in enumerate(door)))
        tube('Pressed door gap','body',[side(interp(long,t),interp(high,t),sign,.001) for t in np.linspace(0,9,55)],
             .0023,m['gasket'])
        for at in (-.81,.81):
            tube('Fender joint','body',[side(at,.248+(belt(at)-.249)*i/22,sign,.001) for i in range(23)],
                 .0016,m['gasket'])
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
    for sign in (-1,1):
        def firewall(u,v):
            x=(2*u-1)*.706
            return x,-sign*(1.72-.11*(1-v)+.034*(1-u*u)),.276+.321*v
        patch('Stamped bulkhead behind removable panels','body',firewall,16,6,m['under'],reverse=sign<0)
    for side_sign in (-1,1):
        block('Pressed sill reinforcement','body',(side_sign*.701,.01,.217),(.135,1.661,.112),m['under'],radius=.017)
    tube('Small-bore exhaust','body',[(-.10,-.97,.176),(-.13,-.31,.172),(.21,.60,.179),(.41,1.43,.202),(.535,1.97,.29)],.024,m['exhaust'])
    block('Oxidized muffler','body',(.405,1.54,.225),(.238,.38,.108),m['exhaust'],radius=.041)
    ring('Hollow rolled tailpipe outlet','exhaust',(.561,2.003,.290),[(0,.029),(.009,.032),(.018,.031),
         (.018,.024),(.005,.023)],m['exhaust'],segments=24,longitudinal=True)
    block('Engine oil pan behind the fascia','engine_bay',(0,-1.15,.501),(.81,.66,.29),m['under'],radius=.039)
    block('Valve cover','engine_bay',(0,-1.19,.67),(.675,.344,.074),m['exhaust'],radius=.015)
    for x in (-.237,-.079,.079,.237):
        tube('Ignition lead','engine_bay',[(x,-1.08,.712),(x+.015,-1.13,.732),(x+.047,-1.29,.706)],.009,m['trim'],near=True)


def exterior_panels(m):
    def hood(k,v):
        lead=fascia_station(1,k)
        at=COWL+(lead-COWL)*v
        edge=width(at)
        crown=.029*(1-k*k)+.0065*exp(-((abs(k)-.65)/.115)**2)*sin(3.14159*v)**2
        return k*edge,-at,belt(at)+crown
    patch('Crowned bolt-on hood pressing','hood_trim',lambda u,v:hood(2*u-1,v),37,24,m['paint'],reverse=True)
    for sign in (-1,1):
        tube('Flush hood to fender gap','body',[hood(sign*.98,i/46) for i in range(47)],.0024,m['gasket'])
    for position in (.013,.991):
        tube('Hood cross-car gap','body',[hood(2*i/58-1,position) for i in range(59)],.0024,m['gasket'])
    for sign,group in ((1,'bumper_front'),(-1,'bumper_rear')):
        back=sign<0
        def bumper(u,v):
            across=2*u-1
            top=.468-.013*abs(across)**2
            bottom=sill(sign*FASCIA_JOIN)+.005
            bulge=(.043 if back else .049)*sin(3.14159*v)**.75
            return fascia_point(sign,across,bottom+(top-bottom)*v,bulge)
        def bumper_return(u,v,top):
            x,y,z=bumper(u,1. if top else 0.)
            return x*(1-.054*v),y+sign*.152*v,z+(.014 if top else .027)*v
        patch('Impact cover with swept wraparound corners',group,bumper,45,11,m['trim'],reverse=back)
        patch('Upper bumper return',group,lambda u,v:bumper_return(u,v,True),40,3,m['trim'],reverse=back)
        patch('Lower bumper return',group,lambda u,v:bumper_return(u,v,False),40,3,m['under'],reverse=not back)
        tube('Bumper belt moulding',group,[bumper(i/60,.78) for i in range(61)],.008,m['trim'])
        face_group='rear_deck' if back else 'body'
        def panel(u,v):
            k=2*u-1
            y=.451-.008*k*k
            crown=(.805-.037*k*k) if back else hood(k,1)[2]
            return fascia_point(sign,k,y+(crown-y)*v)
        patch('Painted fascia panel between lamp housings',face_group,panel,48,12,m['paint'],reverse=back)
        tube('Fascia and bumper panel gap',face_group,[panel(i/60,.035) for i in range(61)],.0024,m['gasket'])
        if back:
            tube('Rear hatch drop glass sill','body',[panel(i/60,.996) for i in range(61)],.006,m['gasket'])
        plate_height=.563 if back else .419
        face_insert('Plate rubber recess',face_group if back else group,sign,0,plate_height,.217,.048,
                    .030 if back else .054,m['gasket'])
        face_insert('Debossed and discoloured unbranded plate',face_group if back else group,sign,0,plate_height,.194,.036,
                    .036 if back else .060,m['plate'])
        for side_sign in (-1,1):
            screw=fascia_point(sign,side_sign*.159,plate_height+.019,.039 if back else .063)
            block('Recessed plate screw',face_group if back else group,screw,(.006,.006,.006),m['exhaust'],radius=.001,near=True)
    face_insert('Recessed centre cooling grille','body',1,0,.574,.346,.065,.012,m['intake'])
    face_insert('Separate lower radiator shield','bumper_front',1,0,.323,.431,.046,.048,m['intake'])
    for z in (.537,.553,.570,.587,.604,.620):
        tube('Fitted cooling grille louver','body',[fascia_point(1,.315*(2*i/24-1),z,.016) for i in range(25)],.0035,m['trim'],sides=6)
    for k in range(15):
        cross=.056*(k-7)
        center=fascia_point(1,cross,.321,.052)
        block('Recessed lower radiator upright','bumper_front',center,(.009,.008,.072),m['darksteel'],radius=.001,near=True)
    block('Recessed hatch handle','rear_deck',fascia_point(-1,0,.691,.014),(.181,.032,.024),m['trim'],radius=.006)
    for k in range(10):
        s=-.50+.031*k
        height=.395+.010*sin(k*2.7)
        curve=[side(s+.021*i,height+.003*i,-1,.003) for i in range(4)]
        tube('Door scrape through paint','body',curve,.0011+(k%3)*.0004,m['scuff'],near=True,sides=5)
    for k in range(8):
        z=.343+.013*sin(k*1.7)
        cross=.69+.016*k
        tube('Rash on the molded bumper corner','bumper_front',
             [fascia_point(1,cross,z,.048),fascia_point(1,cross+.014,z+.0017,.049)],.001,m['scuff'],near=True,sides=5)


def face_insert(name,group,side_sign,cross,height,half_width,half_height,depth,mat):
    # Parameterize all faces against the same swept opening so the panel edge,
    # lens, and inner reflector remain fitted on a curved front/rear fascia.
    def flange(angle,scale,inset):
        x,y=cos(angle),sin(angle)
        return fascia_point(side_sign,cross+half_width*scale*np.sign(x)*abs(x)**.41,
                            height+half_height*scale*np.sign(y)*abs(y)**.41,depth+inset)
    def shape(u,v):
        return flange(tau*u,1.-.998*v,.003*sin(v*1.5708))
    mesh=patch(name,group,shape,32,4,mat,reverse=side_sign<0)
    mesh['relay_lods']=(1.,.68,.46)
    return mesh


def greenhouse(m):
    def windshield(u,v):
        k=2*u-1
        return (k*(.744-.106*v),-(.908-.439*v-.055*k*k+.013*(1-k*k)*sin(3.14159*v)),
                .783+.575*v+.013*(1-k*k)*v)
    def backlight(u,v):
        k=2*u-1
        leading=-fascia_station(-1,k)
        return (k*(.735-.110*v),leading*(1-v)+1.583*v,.804-.037*k*k+.544*v+.021*k*k*v)
    def profile(u,v,sign):
        station=-1.783+2.636*u
        topStation=-1.522+1.979*u
        z=.799+v*(.544+.037*sin(u*3.14159))
        x=.757-.121*v+.009*sin(u*3.14159)
        return sign*x,-(station+(topStation-station)*v),z
    for label,group,shape,rev in (('Laminated windshield','windshield',windshield,False),
                                  ('Rear hatch glass','window_rear',backlight,True)):
        patch(label,group,shape,24,16,m['glass'],reverse=rev)
        corners = ([(i/16,0) for i in range(16)]+[(1,i/10) for i in range(10)]+
                   [(1-i/16,1) for i in range(16)]+[(0,1-i/10) for i in range(10)])
        tube(label+' molded rubber weather seal','body',[shape(u,v) for u,v in corners],.012,m['gasket'],loop=True)
    for sign in (-1,1):
        def shoulder(u,v):
            at=-1.783+2.636*u
            glass_height=.799
            paint_height=belt(at)
            x=.757+(width(at)-.757)*v
            z=glass_height+(paint_height-glass_height)*v+.010*sin(v*3.14159)
            return sign*x,-at,z
        patch('Continuous painted belt shoulder','body',shoulder,28,5,m['paint'],reverse=sign<0)
        for label,station,face,reverse in (('A-pillar windscreen surround',1,windshield,False),
                                            ('C-pillar hatch surround',0,backlight,True)):
            def pillar(u,v):
                g=face((sign+1)*.5,v)
                s=profile(station,v,sign)
                return tuple(g[axis]*(1-u)+s[axis]*u for axis in range(3))
            patch(label,'body',pillar,4,22,m['paint'],reverse=(sign<0)!=reverse)
        for a,b in ((.04,.245),(.26,.538),(.556,.955)):
            def pane(u,v):
                return profile(a+(b-a)*u,v,sign)
            bank='pos' if sign>0 else 'neg'
            patch('Side glazing','window_side_'+bank,pane,10,8,m['glass'],reverse=sign>0)
            outline = [pane(i/10,0) for i in range(10)]+[pane(1,i/6) for i in range(6)]+[
                pane(1-i/10,1) for i in range(10)]+[pane(0,1-i/6) for i in range(6)]
            tube('Side glass weatherstrips','body',outline,.009,m['gasket'],loop=True)
        for u in (.12,.25,.548,.976):
            tube('Pressed steel window pillar','body',[profile(u,v,sign) for v in np.linspace(0,1,16)],.030,m['paint'])
    def roof(u,v):
        k=2*u-1
        return (.638*k,-(-1.61+2.115*v),1.357+(1-k*k)*(.043+.035*sin(3.14159*v)))
    patch('Shallow crowned steel roof','body',roof,25,34,m['paint'],reverse=True)
    for at,face,reverse in ((0,backlight,False),(1,windshield,True)):
        def crossmember(u,v):
            g=face(u,1.)
            s=roof(u,at)
            return tuple(g[axis]*(1-v)+s[axis]*v for axis in range(3))
        patch('Stamped upper glazing header','body',crossmember,46,5,m['paint'],reverse=reverse)
    for sign in (-1,1):
        tube('Roof rain gutter','body',[roof((sign+1)*.5,i/46) for i in range(47)],.005,m['gasket'])
    for x in (-.324,.286):
        end=windshield((x+.744)/1.488,.09)
        tube('Wiper arm and blade','body',[(x,-.878,.784),(end[0]+.087,end[1]-.015,end[2]+.025)],.007,m['trim'],near=True)
        tube('Windshield wiper edge','body',[(end[0]-.077,end[1]-.029,end[2]+.020),
                                           (end[0]+.269,end[1]-.009,end[2]+.031)],.008,m['gasket'],near=True)
    tube('Rear heated window wiper','rear_deck',[(.19,2.001,.803),(-.15,1.884,.951)],.008,m['trim'],near=True)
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
        front_cross,tail_cross = sign*.605,sign*.752
        face_insert('Thin molded headlight bezel',front,1,front_cross,.586,.225,.083,.012,m['gasket'])
        face_insert('Headlight opaque lining and seal',front,1,front_cross,.586,.209,.073,.018,m['liner'])
        face_insert('Inset stamped halogen reflector',front,1,front_cross,.587,.185,.061,.021,m['projector'])
        for i in range(11):
            cross=front_cross+sign*(.032*(i-5))
            margin=.050-.010*abs(i-5)/5
            coords=[fascia_point(1,cross,.587+delta,.024) for delta in (-margin,margin)]
            tube('Pressed flutes inside the halogen lens',front,coords,.0015,m['projector'],near=True,sides=5)
        face_insert('Curved clear halogen cover',front,1,front_cross,.587,.193,.065,.037,m['head'])
        face_insert('Protected front amber indicator','signal_front_'+bank,1,sign*.881,.582,.042,.062,.025,m['indicator'])
        face_insert('Tail lamp rubber lip',rear,-1,tail_cross,.670,.184,.105,.017,m['gasket'])
        face_insert('Opaque taillight casing',rear,-1,tail_cross,.670,.174,.095,.023,m['liner'])
        face_insert('Red prismatic rear position and brake lens',rear,-1,tail_cross,.712,.156,.037,.036,m['tail'])
        face_insert('Fitted rear reversing lens',rear,-1,tail_cross,.605,.155,.020,.034,m['reverse'])
        face_insert('Rear amber lens','signal_rear_'+bank,-1,tail_cross,.650,.155,.021,.036,m['indicator'])
        for x in (tail_cross-.084,tail_cross+.084):
            center=fascia_point(-1,x,.756,.029)
            block('Taillight module captive screw',rear,center,(.006,.006,.007),m['exhaust'],radius=.001,near=True)
        locator('head',sign,fascia_point(1,front_cross,.587,.043),(.135,.052),True)
        locator('front_signal',sign,fascia_point(1,sign*.881,.582,.030),(.032,.050),True)
        locator('tail',sign,fascia_point(-1,tail_cross,.713,.041),(.106,.030),False)
        locator('reverse',sign,fascia_point(-1,tail_cross,.605,.039),(.106,.015),False)
        locator('rear_signal',sign,fascia_point(-1,tail_cross,.649,.041),(.106,.016),False)


def wheels(m):
    def tire_tread(offset,radius,phase):
        width=abs(offset)
        if width>.076 or radius<.274:
            return 0.
        channels=4*(offset+.076)
        dash=(phase*24+channels)%1.
        shoulder=min(1.,(.076-width)/.012,(radius-.274)/.006)
        return .0052*max(0.,1.-6.6*min(dash,1.-dash))*shoulder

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
        tire_geo=ring('Road tire chevron tread and three circumferential grooves',group,hub,tire,m['tire'],
                      segments=96,tread=tire_tread)
        tire_geo['relay_lods']=(1.,.45,.24)
        for radius in (.202,.232):
            rib=ring('Stamped rubber sidewall band',group,hub,[(sign*.093,radius-.003),(sign*.0945,radius),
                (sign*.0925,radius+.002)],m['tire'],segments=40)
            rib['relay_near_only']=True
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
        phase=.58+i*.21
        valve_radius=.158
        valve=(hub[0]+sign*.086,hub[1]+valve_radius*cos(phase),hub[2]+valve_radius*sin(phase))
        tube('Replaceable Schrader valve',group,[valve,(valve[0]+sign*.014,valve[1],valve[2]+.006)],
             .0042,m['gasket'],near=True,sides=6)
        disk=(hub[0]-sign*.046,hub[1],hub[2])
        radius=.124 if i<2 else .111
        ring('Disc or drum behind the rim','brake'+str(i),disk,[(-.015,.002),(-.015,radius),(.015,radius),(.015,.002)],m['rotor'])
        if i<2:
            for rad in (.092,.104,.115):
                wear=ring('Disc brake swept wear surface','brake'+str(i),disk,
                          [(sign*.0152,rad),(sign*.0157,rad+.002),(sign*.0152,rad+.004)],m['lug'],segments=34)
                wear['relay_close_only']=True
            block('Front floating caliper','brake'+str(i),(disk[0],disk[1]-.051,disk[2]+.087),(.061,.079,.075),m['exhaust'],radius=.014)
            tube('Brake pad retaining pin','brake'+str(i),[(disk[0]+sign*.03,disk[1]-.077,disk[2]+.074),
                 (disk[0]+sign*.03,disk[1]-.024,disk[2]+.096)],.0028,m['lug'],near=True,sides=6)


def cabin(m):
    block('Quiet gray cabin floor','cabin',(0,.188,.359),(1.418,2.588,.066),m['carpet'])
    block('Low center tunnel','cabin',(0,.24,.455),(.229,1.789,.146),m['dash'],radius=.051)
    block('Injection molded stock dashboard','cabin',(0,-.66,.787),(1.435,.448,.184),m['dash'],radius=.057)
    block('Upper instrument brow','cabin',(-.361,-.703,.900),(.438,.271,.104),m['dash'],radius=.041)
    block('Black gauge pod','cabin',(-.367,-.545,.860),(.314,.040,.093),m['gasket'],radius=.018)
    for x in (-.579,-.126,.132,.575):
        block('Rectangular dashboard vent recess','cabin',(x,-.432,.823),(.108,.025,.058),m['gasket'],radius=.006)
        for k in range(4):
            block('Individual dash register blade','cabin',(x,-.414,.805+k*.011),(.098,.010,.0035),m['trim'],
                  radius=.001,angle=.20,near=True)
    block('Cream fabric dome lamp','cabin',(0,-.17,1.350),(.132,.073,.018),m['plate'],radius=.009,near=True)
    for sign in (-1,1):
        x=sign*.377
        block('Fabric seat cushion','cabin',(x,.142,.550),(.493,.563,.136),m['cloth'],radius=.057)
        block('Upholstered seat back','cabin',(x,.333,.821),(.435,.143,.536),m['cloth'],radius=.061,angle=.166)
        block('Cloth headrest','cabin',(x,.37,1.130),(.309,.145,.143),m['cloth'],radius=.033)
        for side_sign in (-1,1):
            across=x+side_sign*.172
            coords=[(across,-.103+j*.015,.600+.012*sin(3.14159*j/23)) for j in range(24)]
            tube('Seat cushion bolster piping','cabin',coords,.0029,m['belt'],near=True,sides=5)
            block('Cloth seat side bolster','cabin',(across,.274,.829),(.083,.090,.407),m['cloth'],
                  radius=.037,angle=.166)
            tube('Exposed headrest post','cabin',[(x+side_sign*.079,.361,1.048),(x+side_sign*.079,.366,1.103)],
                 .007,m['exhaust'],near=True,sides=8)
        block('Door card with window crank','cabin',(sign*.713,.08,.605),(.115,1.654,.393),m['dash'],radius=.033)
        block('Molded armrest','cabin',(sign*.647,.075,.638),(.132,.451,.055),m['under'],radius=.022)
        block('Door card pocket and pull cup','cabin',(sign*.645,.168,.490),(.066,.443,.071),m['gasket'],radius=.018)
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
    for x in (-.081,.087):
        block('Cassette radio tuning knob','cabin',(x,-.398,.764),(.021,.017,.021),m['trim'],radius=.005,near=True)
    for k in range(5):
        block('Weathered HVAC button','cabin',((k-2)*.039,-.403,.745),(.032,.009,.017),m['dash'],radius=.003,near=True)
    tube('Manual gear lever','cabin',[(.02,-.096,.494),(.03,-.076,.665),(.03,-.069,.718)],.017,m['exhaust'])
    block('Worn shift knob','cabin',(.03,-.069,.719),(.074,.073,.059),m['gasket'],radius=.019)
    for y in (.100,.137,.174,.211):
        block('Rubber gear gaiter fold','cabin',(.027,y-.21,.477+(.211-y)*.089),(.122,.032,.028),m['gasket'],radius=.006,near=True)
    tube('Mechanical hand brake lever','cabin',[(.086,.352,.488),(.090,.109,.533),(.09,.062,.546)],.022,m['trim'])
    block('Hand brake release button','cabin',(.090,.049,.551),(.017,.018,.018),m['exhaust'],radius=.003,near=True)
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
    tube('Turn indicator stalk','cabin',[(-.433,-.474,.831),(-.565,-.444,.848)],.009,m['trim'],near=True,sides=6)
    tube('Wiper speed stalk','cabin',[(-.334,-.472,.827),(-.204,-.435,.799)],.009,m['trim'],near=True,sides=6)
    for x in (-.442,-.305):
        center=(x,-.521,.864)
        gauge = [(x+.040*cos(tau*i/28),center[1],.864+.040*sin(tau*i/28)) for i in range(28)]
        tube('Stamped instrument bezel','cabin',gauge,.005,m['exhaust'],loop=True,near=True)
        for i in range(9):
            angle=tau*(.09+.08*i)
            tick=[(x+r*cos(angle),center[1]+.003,.864+r*sin(angle)) for r in (.027,.034)]
            tube('Analog instrument tick','cabin',tick,.0018,m['plate'],near=True,sides=5)
        tube('Analog instrument pointer','cabin',[center,(x+.012,center[1]+.006,.894)],.0024,m['tail'],near=True)
    block('Rearview mirror adhesive shoe','cabin',(0,-.515,1.289),(.043,.023,.032),m['gasket'],radius=.005)
    tube('Windshield-mounted mirror stalk','cabin',[(0,-.505,1.286),(0,-.468,1.271),(0,-.439,1.252)],
         .008,m['trim'])
    block('Day-night mirror housing','cabin',(0,-.435,1.252),(.207,.032,.065),m['trim'],radius=.010)
    block('Inset rearview mirror glass','cabin',(0,-.418,1.252),(.189,.003,.050),m['silver'],radius=.004)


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
    fade=.89+.017*np.sin(x*11+y*9)+.027*np.cos(y*18+x*5)+.011*rng.normal(size=x.shape)
    chips=(rng.random(x.shape)<.006) & ((y>.69) | (x>.83))
    fade=np.clip(fade,0.77,.999)
    fade[chips]=.63
    texture(mats['paint'],folder,'Gritline paint wear',np.uint8(255*np.repeat(fade[...,None],3,axis=2)))
    weave=.46+.057*np.sin(x*256*3.14159)*np.sin(y*256*3.14159)
    wear=.16+.045*np.sin(y*21+x*19)+.042*rng.normal(size=x.shape)
    cloth=np.clip((weave+wear)[...,None]*np.array([.78,.74,.61])*255,0,255)
    texture(mats['cloth'],folder,'Gritline cabin cloth',cloth.astype(np.uint8))
    return mats


def save_authoring_view(scene_path, paint):
    # The game tints the neutral wear atlas with the active paint finish.
    # Give the editable scene that same tint after exporting its neutral atlas.
    nodes=paint.node_tree.nodes
    links=paint.node_tree.links
    base=nodes.get('Principled BSDF').inputs['Base Color']
    source=base.links[0].from_socket
    tint=nodes.new('ShaderNodeMixRGB')
    tint.blend_type='MULTIPLY'
    tint.inputs[0].default_value=1.
    tint.inputs[2].default_value=(*PAINT,1.)
    links.new(source,tint.inputs[1])
    links.new(tint.outputs[0],base)
    bpy.ops.wm.save_as_mainfile(filepath=str(scene_path.resolve()),compress=True)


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
        export(args.glb.resolve())
        if args.blend:
            save_authoring_view(args.blend,m['paint'])


if __name__=='__main__':
    main()
