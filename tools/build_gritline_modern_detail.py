"""Family-specific glazing rake and road wheels on the stock hardpoints."""

from math import cos, pi, sin, tau

import bpy
from mathutils import Vector

from build_gritline_nose import smoothstep


GLAZING = {
    'Compact': (.043,.012), 'Hatchback': (.065,.016), 'Sedan': (.089,.022),
    'Wagon': (.075,.014), 'Roadster': (.084,.018), 'Van': (.032,.008), 'Pickup': (.051,.012),
}
WHEELS = {
    'Hatchback': (6,.150,.41), 'Sedan': (8,.112,.35), 'Wagon': (5,.106,.42),
    'Roadster': (5,.234,.28), 'Pickup': (6,.041,.44),
}


def shape_canopy(scene,style):
    sweep,taper=GLAZING[style]
    shell_groups=('body','window_','windshield')
    headliner=('Inset fabric roof liner','Stowed fabric sun visor','Visor pivot mount',
               'Interior dome lamp','Cream fabric dome','Rearview mirror adhesive shoe',
               'Windshield-mounted mirror','Day-night mirror housing','Inset rearview mirror glass')
    for obj in scene.objects:
        if obj.type!='MESH':
            continue
        group=obj.get('relay_group','')
        if not (group.startswith(shell_groups) or group=='cabin' and obj.name.startswith(headliner)):
            continue
        world=obj.matrix_world
        if max((world@Vector(corner)).z for corner in obj.bound_box)<=.83:
            continue
        inverse=world.inverted()
        for vert in obj.data.vertices:
            x,y,z=world@vert.co
            high=smoothstep((z-.83)/.46)
            if high:
                lead=smoothstep((.34-y)/1.07)
                vert.co=inverse@Vector((x*(1.-taper*high),y+sweep*high*lead,z))
        obj.data.update()


def finish_wheels(scene,api,style):
    if style not in WHEELS:
        return
    count,sweep,solidity=WHEELS[style]
    machined=bpy.data.materials['Wheel spokes']
    dark=bpy.data.materials['Wheel barrels']
    for obj in list(scene.objects):
        if obj.type=='MESH' and obj.get('relay_group','').startswith('wheel') and obj.name.startswith((
                'Ventilated wheel disc spoke','Mismatched silver replacement hubcap')):
            bpy.data.objects.remove(obj,do_unlink=True)
    for corner in range(4):
        axle,height,station=scene[f'relay_pivot_wheel{corner}']
        sign=1 if axle>0 else -1
        group='wheel'+str(corner)
        for i in range(count):
            start=tau*i/count

            def point(u,v,depth=0.):
                radius=.103+.072*v
                width=solidity*(1.+.30*sin(pi*v)-.38*v)
                angle=start+sign*(sweep*v+(u-.5)*width)
                face=.067+.023*v+.008*sin(pi*v)
                return (axle+sign*(face+depth),-station+radius*cos(angle),height+radius*sin(angle))

            def spoke(u,v):
                return point(u,v,.003*sin(pi*u)*sin(pi*v))

            api.patch('Machined swept alloy spoke',group,spoke,6,9,machined,reverse=sign<0)
            for edge in (0.,1.):
                api.patch('Cast alloy spoke return',group,lambda u,v:point(edge,u,-.013*v),
                          8,2,dark,reverse=(edge==0.)==(sign<0))
        api.ring('Recessed alloy center insert',group,(axle,-station,height),
                 [(sign*x,r) for x,r in ((.077,.003),(.091,.018),(.092,.027),(.088,.032),(.078,.033))],
                 dark,segments=32)
