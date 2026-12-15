"""Molded Gritline interiors shared across the seven body styles."""

from math import copysign, cos, exp, pi, sin, tau

import bpy
from mathutils import Vector
from mathutils.bvhtree import BVHTree


# Darker trim for the working vans, satin accents for the saloon and wagon,
# and a warmer stitch on the open car. Seat cloth retains its packed weave.
TRIM = {
    'Compact': ((.067,.096,.099), (.15,.23,.25), .84),
    'Hatchback': ((.073,.081,.090), (.33,.17,.14), .92),
    'Sedan': ((.082,.096,.109), (.38,.43,.48), 1.00),
    'Wagon': ((.070,.095,.086), (.30,.38,.32), .97),
    'Roadster': ((.084,.062,.054), (.53,.24,.13), 1.18),
    'Van': ((.042,.051,.056), (.22,.25,.24), .76),
    'Pickup': ((.055,.061,.064), (.36,.29,.19), .84),
}


def _named(scene, prefix):
    return [obj for obj in scene.objects if obj.type=='MESH' and obj.name.startswith(prefix)]


def _drop(scene, names):
    for obj in list(scene.objects):
        if obj.type=='MESH' and obj.get('relay_group') in ('cabin','steering') and obj.name.startswith(names):
            bpy.data.objects.remove(obj,do_unlink=True)


def _box_sample(corners, x, y, z):
    bottom=corners[0].lerp(corners[1],x).lerp(corners[3].lerp(corners[2],x),y)
    top=corners[4].lerp(corners[5],x).lerp(corners[7].lerp(corners[6],x),y)
    return bottom.lerp(top,z)


def _shell(api, template, axis, shape, sides, *, stiffness=3., relief=None, facing=None):
    """Subdivide a stock block into a shaped skin in its original local frame."""
    corners=[v.co.copy() for v in template.data.vertices]
    if len(corners)!=8:
        raise ValueError(f'Cannot fit trim to {template.name}: stock block expected')
    group=template['relay_group']
    materials=list(template.data.materials)
    a,b=(axis+1)%3,(axis+2)%3
    rings=[]
    uv=[]
    for t,wa,wb in shape:
        for i in range(sides):
            angle=i*tau/sides
            c,s=cos(angle),sin(angle)
            q=[.5,.5,.5]
            q[axis]=t
            q[a]+=.5*wa*copysign(abs(c)**(2./stiffness),c)
            q[b]+=.5*wb*copysign(abs(s)**(2./stiffness),s)
            if relief:
                relief(q)
            point=_box_sample(corners,*q)
            rings.append(point)
            uv.append((point.x*8+point.y*5.,point.z*8+point.y*7.))
    faces=[]
    for row in range(len(shape)-1):
        for col in range(sides):
            i=row*sides+col
            j=row*sides+(col+1)%sides
            faces.append((i,j,j+sides,i+sides))
    faces.extend((tuple(reversed(range(sides))),tuple(range(len(rings)-sides,len(rings)))))
    geometry=api.surface(template.name+' shaped',group,rings,faces,materials[0],smooth=True,uv=uv)
    old=template.data
    template.modifiers.clear()
    template.data=geometry.data
    if facing:
        template.data.materials.append(facing)
        for face in template.data.polygons[:-2]:
            ids=face.vertices[:2]
            phase=(((ids[0]%sides+.5)%sides)*tau/sides)
            # Inset section across the center of the face, bounded by the
            # built-in bolsters rather than a second surface laid on top.
            if abs(cos(phase))>.76:
                face.material_index=1
    bpy.data.objects.remove(geometry,do_unlink=True)
    if not old.users:
        bpy.data.meshes.remove(old)
    template.data.name=template.name+' sculpted surface'
    return corners


_SOFT = ((0.,.66,.48),(.055,.91,.85),(.16,.99,.99),(.58,1.,1.),(.84,.99,.99),(.945,.90,.85),(1.,.65,.48))
_SHOULDER = ((0.,.67,.68),(.07,.82,.86),(.23,.87,.96),(.42,.91,.94),(.63,.98,.90),
             (.77,1.,.85),(.86,.95,.77),(.95,.83,.66),(1.,.61,.39))
_CUSHION = ((0.,.50,.70),(.055,.82,.91),(.15,.96,.98),(.35,1.,1.),(.68,.95,.98),
            (.87,.86,.89),(.96,.75,.73),(1.,.55,.53))
_HEADREST = ((0.,.72,.60),(.095,.88,.81),(.25,.98,.94),(.54,1.,1.),(.80,.94,.92),(.95,.83,.72),(1.,.67,.54))


def _seatback(q, sport):
    x,y,z=q
    forward=max(0.,1.-y*2.)
    bolster=exp(-((abs(2.*x-1.)-.73)/.225)**2)
    lumbar=exp(-((z-.37)/.21)**2)
    if y<.5:
        # Sculpt side and lumbar support into the actual upholstery surface.
        q[1] -= forward*((.12+.071*sport)*bolster*sin(pi*z)**.82+.095*lumbar)


def _cushion(q):
    x,y,z=q
    if z>.50:
        side=exp(-((abs(x*2.-1.)-.66)/.24)**2)
        q[2] += .047*side*sin(pi*y)**.75*((z-.5)*2.)


def _seats(scene, api, accent, stitch, sport):
    _drop(scene,('Cloth seat side bolster','Seat cushion bolster piping'))
    for ob in _named(scene,'Upholstered seat back'):
        relief=lambda q:_seatback(q,sport)
        corners=_shell(api,ob,2,_SHOULDER,24,stiffness=3.0,relief=relief,facing=accent)
        # A fine, near-LOD seam follows the contour in world coordinates.
        matrix=ob.matrix_world
        for hand in (-1.,1.):
            line=[]
            for k in range(13):
                z=.19+.615*k/12
                q=[.5+hand*(.255+.056*sin(pi*z)),.105,z]
                relief(q)
                q[1]-=.015
                line.append(matrix@_box_sample(corners,*q))
            api.tube('Contour seatback piping','cabin',line,.00145,stitch,near=True,sides=5)['relay_close_only']=True
    for ob in _named(scene,'Fabric seat cushion'):
        _shell(api,ob,1,_CUSHION,22,stiffness=3.6,relief=_cushion)
    for ob in _named(scene,'Cloth headrest')+_named(scene,'Rear bench low head restraint'):
        _shell(api,ob,2,_HEADREST,20,stiffness=2.65)
    for ob in _named(scene,'Rear cloth bench cushion'):
        _shell(api,ob,1,_CUSHION,22,stiffness=4.2,relief=_cushion)
    for ob in _named(scene,'Folding rear seatback'):
        _shell(api,ob,2,_SOFT,22,stiffness=4.2)


def _roll_profile(api, name, center, section, material, *, segments=28, vertical=False, near=False):
    cx,cy,cz=center
    vertices=[]
    for shift,radius in section:
        for index in range(segments):
            angle=tau*index/segments
            x=cx+radius*cos(angle)
            across=radius*sin(angle)
            vertices.append((x,cy+across,cz+shift) if vertical else (x,cy+shift,cz+across))
    faces=[]
    for row in range(len(section)-1):
        for i in range(segments):
            a=row*segments+i
            b=row*segments+(i+1)%segments
            face=(a,b,b+segments,a+segments)
            faces.append(face if vertical else face[::-1])
    return api.surface(name,'cabin',vertices,faces,material,smooth=True,near=near)


def _rounded_switch(api,name,center,size,mat,radius):
    unit=api.block(name,'cabin',center,size,mat,radius=radius,soft=True,near=True)
    unit['relay_close_only']=True
    return unit


def _dash(scene,api,trim,display,style):
    soft=bpy.data.materials['Soft dash']
    trim_black=bpy.data.materials['Textured trim']
    gasket=bpy.data.materials['Weather seal']
    silver=bpy.data.materials['Desilvered mirror']
    dashboard=_named(scene,'Injection molded stock dashboard')[0]
    _drop(scene,('Rectangular dashboard vent recess','Individual dash register blade','Air vent thumb slider',
                 'Factory radio cassette slot','Faded radio display','Cassette radio tuning knob','Weathered HVAC button',
                 'Radio LCD channel marking','Plastic glove box cover','Glove compartment release',
                 'Lower console climate control surround','Mechanical climate dial','Climate dial registration mark'))

    def sculpt(q):
        x,y,z=q
        outboard=abs(x*2.-1.)
        # Rake the padded upper edge away from the glass beneath each A-pillar.
        q[1]+=.22*(1.-y)*z*z+.044*outboard*outboard
        q[2]-=.09*outboard*outboard

    _shell(api,dashboard,0,((0.,.56,.63),(.022,.86,.84),(.07,.95,.97),(.22,.99,1.),(.50,1.,1.),
                          (.78,.99,1.),(.93,.95,.97),(.978,.86,.84),(1.,.56,.63)),
           24,stiffness=4.2,relief=sculpt)
    skin=BVHTree.FromPolygons([dashboard.matrix_world@v.co for v in dashboard.data.vertices],
                              [face.vertices[:] for face in dashboard.data.polygons])

    def fitted_y(x,z):
        hit,*_=skin.ray_cast((x,.36,z),(0.,-1.,0.))
        return hit.y if hit is not None else -.444

    for vent in _named(scene,('Upper glass demister vent','Demister register')):
        points=[vent.matrix_world@v.co for v in vent.data.vertices]
        x=sum(p.x for p in points)/len(points)
        y=sum(p.y for p in points)/len(points)
        hit,*_=skin.ray_cast((x,y,1.05),(0.,0.,-1.))
        if hit is not None:
            vent.location.z+=hit.z-min(p.z for p in points)-.001

    # The padded lower grip and visor remain separate from the mechanical
    # dials and their pivots. A single level highlight sweeps across the dash.
    dash_y=fitted_y(.006,.800)
    accent_path=[]
    for i in range(25):
        t=i/24.
        x=.666*(2*t-1.)
        sweep=abs(x/.666)
        z=.815-.014*sweep**2
        accent_path.append((x,fitted_y(x,z)+.0015,z))
    api.tube('Swept satin dashboard edge','cabin',accent_path,.005,trim,near=True,sides=7)

    ports=((- .563,.806),(.569,.806))
    if style=='Roadster':
        for x,z in ports:
            y=max(fitted_y(x+dx,z+dz) for dx in (-.033,0.,.033) for dz in (-.028,0.,.028))+.008
            _roll_profile(api,'Circular dashboard vent bezel',(x,y,z),
                          [(-.019,.044),(.001,.043),(.007,.036),(.002,.030),(-.012,.029)],trim,near=True)
            api.block('Vent dark core','cabin',(x,y-.017,z),(.050,.012,.050),gasket,radius=.013,soft=True,near=True)
            for j in range(4):
                blade=(j-1.5)*.010
                _rounded_switch(api,'Turbine register blade',(x,y-.003,z+blade),(.047,.006,.0031),trim_black,.001)
    else:
        for x,z in ports:
            y=max(fitted_y(x+dx,z+dz) for dx in (-.063,0.,.063) for dz in (-.016,0.,.016))+.002
            _rounded_switch(api,'Slim dashboard air register',(x,y,z),(.155,.024,.048),gasket,.012)
            for j in range(3):
                _rounded_switch(api,'Recessed air guide',(x,y+.012,z+(j-1)*.011),(.126,.004,.0045),trim_black,.001)
            _rounded_switch(api,'Register thumb catch',(x+.019,y+.014,z),(.024,.005,.009),trim,.0016)

    # Flushed rectangular center stack, left of the existing left-hand wheel.
    # Keep the actual speedometer and tachometer on their original pivots.
    display_y=dash_y+.018
    large=style in ('Sedan','Wagon','Roadster')
    width=.272 if large else .237
    height=.121 if large else .099
    deck_z=.800
    api.block('Flush multimedia surround','cabin',(.006,display_y-.011,deck_z),
              (width+.025,.070,height+.028),soft,radius=.015,soft=True)
    api.block('Recessed multimedia infill','cabin',(.006,display_y+.025,deck_z),
              (width,.007,height),gasket,radius=.010,soft=True,near=True)
    api.block('Matte instrument screen','cabin',(.006,display_y+.029,deck_z),
              (width-.012,.004,height-.015),display['screen'],radius=.007,soft=True,near=True)
    # Very low-emission status lines and an abstract map path are packed as
    # geometry. The original instrument, cloth and door speaker maps are reused.
    py=display_y+.0314
    x_start=.006-width*.37
    screen_top=deck_z+height*.31
    for length,offset in ((width*.34,.0),(width*.20,.015),(width*.27,.028)):
        _rounded_switch(api,'Screen status rule',(x_start+length*.5,py,screen_top-offset),
                        (length,.0009,.003),display['line'],.0003)
    path=[(.031+i*.013,py,deck_z-.025+(.007*((i+1)%3))) for i in range(5)]
    api.tube('Display navigation trace','cabin',path,.0016,display['line'],near=True,sides=5)['relay_close_only']=True
    _rounded_switch(api,'Active route position',(path[-1][0],py+.0003,path[-1][2]),(.006,.001,.006),trim,.0004)

    control_z=deck_z-height*.55-.039
    api.block('Soft climate control plinth','cabin',(.007,display_y-.009,control_z),
              (.239,.049,.048),trim_black,radius=.012,soft=True,near=True)
    for x in (-.068,.008,.084):
        _roll_profile(api,'Textured temperature dial',(x,display_y+.018,control_z),
                      [(-.006,.014),(.003,.014),(.007,.012),(.007,.004)],gasket,segments=16,near=True)
        _rounded_switch(api,'Temperature index',(x,display_y+.026,control_z+.009),(.003,.001,.005),silver,.0004)
    for x in (-.057,.069):
        y=display_y-.011
        _rounded_switch(api,'Flush rear demist button',(x,y,control_z-.052),(.037,.013,.012),trim_black,.0025)

    # The passenger glove box curves back into the A-pillar. Keep the shut
    # line flush on the occupant-facing side rather than overlaying a block.
    points=[]
    for i in range(36):
        theta=tau*i/36.
        cx,sz=cos(theta),sin(theta)
        x=-.394+.213*copysign(abs(cx)**.55,cx)
        z=.748+.048*copysign(abs(sz)**.55,sz)
        points.append((x,fitted_y(x,z)+.0015,z))
    api.tube('Passenger glove-box reveal','cabin',points,.0018,gasket,loop=True,near=True,sides=5)
    _rounded_switch(api,'Flush glove-box release',(-.391,fitted_y(-.391,.761)+.004,.761),(.079,.012,.018),trim,.003)


def _door_trim(scene,api,trim,stitch):
    soft=bpy.data.materials['Soft dash']
    black=bpy.data.materials['Weather seal']
    under=bpy.data.materials['Undertray']
    panels=_named(scene,'Door card with window crank')
    _drop(scene,('Manual window winding lever','Door card pocket and pull cup','Molded armrest'))
    for panel in panels:
        world=[panel.matrix_world@v.co for v in panel.data.vertices]
        side=1. if sum(v.x for v in world)>0. else -1.
        y0=min(v.y for v in world)
        y1=max(v.y for v in world)

        def roll(q):
            x,y,z=q
            inner=(1.-x) if side>0. else x
            q[0] += -side*.29*inner*sin(pi*y)**2*sin(pi*z)**2

        _shell(api,panel,1,((0.,.58,.81),(.035,.87,.93),(.18,1.,.98),(.50,1.,1.),(.81,.98,.97),(.95,.82,.89),(1.,.59,.77)),
               24,stiffness=4.25,relief=roll)
        start=y0+.25*(y1-y0)
        stop=y0+.59*(y1-y0)

        def rest(u,v):
            y=start+(stop-start)*u
            taper=.52+.48*sin(pi*u)**.58
            rolled=sin(pi*v)
            return side*(.654-.073*taper*rolled),y,.625+.037*rolled*taper+.007*cos(pi*u)-.015*v

        pad=api.patch('Sculpted door armrest','cabin',rest,18,8,soft,reverse=side<0)
        pad.modifiers.new('Armrest padding return','SOLIDIFY').thickness=.006
        edge=[rest(i/25.,.53) for i in range(26)]
        api.tube('Soft-touch armrest edge','cabin',edge,.003,trim,near=True,sides=7)
        z=.646
        switch_y=start+.126
        panel_face=side*.593
        _rounded_switch(api,'Power window switch surround',(panel_face,switch_y,z+.004),(.033,.098,.022),black,.007)
        for i in range(2):
            _rounded_switch(api,'Power window rocker',(side*.585,switch_y+(i-.5)*.029,z+.014),(.019,.021,.010),trim,.003)
        pocket_y=start+.224
        api.block('Molded lower door map pocket','cabin',(side*.621,pocket_y,.459),(.074,.329,.066),under,
                  radius=.015,soft=True)
        api.block('Recessed opening beneath door pocket lip','cabin',(side*.591,pocket_y,.481),(.012,.291,.020),black,
                  radius=.005,soft=True,near=True)
        seam=[(side*(.649-.016*sin(pi*i/20.)),start-.107+(stop-start+.148)*i/20.,.699+.011*sin(pi*i/20.)) for i in range(21)]
        api.tube('Upholstery door insert seam','cabin',seam,.00155,stitch,near=True,sides=5)['relay_close_only']=True


def _console(scene,api,trim):
    soft=bpy.data.materials['Soft dash']
    black=bpy.data.materials['Weather seal']
    for ob in _named(scene,'Low center tunnel')+_named(scene,'Worn shift knob'):
        _shell(api,ob,1,_SOFT,20,stiffness=3.6)
    api.block('Satin central console rail','cabin',(.0,.091,.524),(.205,.340,.036),soft,radius=.017,soft=True)
    api.tube('Shaped central console perimeter','cabin',[(-.084,-.062,.54),(-.095,-.038,.542),(-.095,.197,.542),
             (-.078,.246,.541),(.079,.246,.541),(.095,.197,.542),(.095,-.038,.542),(.084,-.062,.54)],
             .0021,trim,near=True,sides=6)
    for y in (.212,.315):
        center=(-.037,y,.557 if y<.3 else .531)
        _roll_profile(api,'Recessed drink-holder rim',center,
                      [(-.025,.031),(-.002,.040),(.002,.041),(.006,.039),(.004,.035),(-.023,.031)],black,
                      segments=24,vertical=True,near=True)
        api.block('Rubber drink-holder insert','cabin',(center[0],center[1],center[2]-.023),(.056,.056,.005),black,
                  radius=.004,soft=True,near=True)


def _steering(scene,api,trim):
    soft=bpy.data.materials['Soft dash']
    black=bpy.data.materials['Weather seal']
    _drop(scene,('Round steering spoke','Horn pad insert'))
    for ob in _named(scene,'Steering horn center'):
        _shell(api,ob,1,_SOFT,20,stiffness=3.8)
    px,pz,station=scene['relay_pivot_steering']
    py=-station
    for sign in (-1.,1.):
        def spoke(u,v):
            x=px+sign*(.063+.094*u)
            w=.026-.011*u
            return x,py+.019-.013*u-.008*sin(pi*v),pz+.008+.012*u+(2*v-1.)*w
        api.patch('Flattened padded steering spoke','steering',spoke,10,5,soft,reverse=sign<0)
        api.tube('Satin spoke accent','steering',[spoke(.26+.60*i/10.,.79) for i in range(11)],.0021,trim,
                 near=True,sides=6)
    def lower(u,v):
        width=.033-.012*u
        return px+(2*v-1.)*width,py+.024+.038*u-.008*sin(pi*v),pz-.038-.102*u
    api.patch('Molded lower steering spoke','steering',lower,10,5,black,reverse=True)


def apply(scene, api, style):
    """Round and refit the shared cabin without changing the rigid vehicle pivots."""
    low,metal,sport=TRIM[style]
    accent=api.material('Seat side upholstery',low,.735)
    stitch=api.material('Cabin piping and satin trim',metal,.59,.19)
    dark=api.material('Cabin anti-glare display',(.009,.027,.035),.49,.02)
    ui=api.material('Cabin display marks',(.099,.202,.213),.62)
    shader=ui.node_tree.nodes.get('Principled BSDF')
    shader.inputs['Emission Color'].default_value=(.084,.182,.199,1.)
    shader.inputs['Emission Strength'].default_value=.23
    bpy.context.view_layer.update()
    _seats(scene,api,accent,stitch,sport)
    _dash(scene,api,stitch,{'screen':dark,'line':ui},style)
    _door_trim(scene,api,stitch,stitch)
    _console(scene,api,stitch)
    _steering(scene,api,stitch)
    bpy.context.view_layer.update()
