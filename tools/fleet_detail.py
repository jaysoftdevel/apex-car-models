"""Editable metre-scale assemblies shared by the new fleet preparation scripts."""

from collections import defaultdict
from math import cos, sin, tau
import bpy

from model_vehicle import Trim, composite_collection, wheel_pivot, assign


class Components:
    """Build a compact Blender mesh for each assembly and material."""
    def __init__(self):
        self.parts=defaultdict(lambda: ([],[]))

    def face(self, group, finish, points):
        vertices,faces=self.parts[group,finish]
        at=len(vertices)
        vertices.extend(points)
        faces.append(tuple(range(at,len(vertices))))

    def object_mesh(self, collection, name, group, finish, vertices, faces, smooth=False):
        mesh=bpy.data.meshes.new(name)
        mesh.from_pydata(vertices,[],faces)
        mesh.update()
        obj=bpy.data.objects.new(name,mesh)
        collection.objects.link(obj)
        assign(obj,finish,group)
        for polygon in mesh.polygons:
            polygon.use_smooth=smooth
        return obj

    def finish(self, collection):
        for (group,finish),(points,faces) in self.parts.items():
            obj=self.object_mesh(collection,group+" "+finish,group,finish,points,faces)
            obj["relay_lods"]=[1.,.51,.22]
            # Weld shared edges before scene export so LOD decimation can simplify curved strips.
            import bmesh
            edit=bmesh.new()
            edit.from_mesh(obj.data)
            bmesh.ops.remove_doubles(edit,verts=list(edit.verts),dist=.000045)
            bmesh.ops.recalc_face_normals(edit,faces=list(edit.faces))
            edit.to_mesh(obj.data)
            edit.free()
            if finish in ("Tire","Wheel barrels","Wheel lips","Brake steel"):
                for polygon in obj.data.polygons:
                    polygon.use_smooth=True


def wheel_surface(build,group,material,hub,sign,profile,segments=72,tread=False):
    x,y,z=hub
    for ring,(a,r) in enumerate(profile):
        b,s=profile[(ring+1)%len(profile)]
        def point(w,radius,i,notch=False):
            angle=tau*i/segments
            if tread and notch:
                v=(i+ring*3)%10
                radius-=.0017 if v in (0,1) else .0
            return (x+sign*w,y+radius*cos(angle),z+radius*sin(angle))
        for i in range(segments):
            build.face(group,material,(point(a,r,i,abs(a)<.058),point(b,s,i,abs(b)<.058),
                                        point(b,s,i+1,abs(b)<.058),point(a,r,i+1,abs(a)<.058)))


def spoke(build,group,material,hub,sign,axial,ro,ri,angle,sweep,width):
    x,y,z=hub
    def p(depth,r,b):
        return (x+depth*sign,y+r*cos(b),z+r*sin(b))
    a,b,c,d=(p(axial,ri,angle-width),p(axial,ri,angle+width),
             p(axial+.013,ro,angle+sweep+width*.62),p(axial+.013,ro,angle+sweep-width*.62))
    E=[(q[0]-.022*sign,q[1],q[2]) for q in (a,b,c,d)]
    build.face(group,material,(a,b,c,d))
    build.face(group,material,tuple(E[::-1]))
    for i,point in enumerate((a,b,c,d)):
        nxt=(i+1)%4
        build.face(group,material,(point,E[i],E[nxt],(a,b,c,d)[nxt]))


def wheels(config,coords):
    group=composite_collection("Axles and brake assemblies")
    build=Components()
    for i,(x,y,radius,width) in enumerate(coords):
        corner=f"wheel{i}"
        brake=f"brake{i}"
        sign=-1. if x<0. else 1.
        hub=(x,y,radius)
        wheel_pivot(bpy.context.scene,i,tuple(map(float,(x,radius,-y))))
        rim=radius*(.706 if config.cabin=="authored" else .753)
        w=width*.5
        profile=((-w*.75,rim),(-w*.98,radius*.858),(-w,radius*.936),
                 (-w*.89,radius*.978),(-w*.72,radius),(-w*.42,radius),
                 (-w*.37,radius-.0037),(-w*.32,radius),(-w*.04,radius),
                 (0.,radius-.0039),(w*.04,radius),(w*.32,radius),(w*.37,radius-.0037),
                 (w*.42,radius),(w*.72,radius),(w*.89,radius*.978),(w,radius*.936),
                 (w*.98,radius*.858),(w*.75,rim))
        wheel_surface(build,corner,"Tire",hub,sign,profile,96,True)
        wheel_surface(build,corner,"Wheel barrels",hub,sign,
                      ((-w*.77,rim*.92),(-w*.77,rim),(w*.75,rim),(w*.75,rim*.91)),60)
        wheel_surface(build,corner,"Wheel lips",hub,sign,
                      ((w*.80,rim*.914),(w*.74,rim*.947),(w*.80,rim),
                       (w*.93,rim*.991),(w*.94,rim*.931)),72)
        wheel_surface(build,corner,"Wheel spokes",hub,sign,
                      ((w*.72,.012),(w*.72,rim*.228),(w*.84,rim*.246),
                       (w*.90,rim*.20),(w*.90,.009)),40)
        for j in range(config.spokes):
            angle=tau*j/config.spokes
            width_angle=.19 if config.spokes<=6 else .112
            sweep=.0 if config.spokes==5 else (.14 if i%2 else -.14)
            spoke(build,corner,"Wheel spokes",hub,sign,w*.69,rim*.947,rim*.214,angle,sweep,width_angle)
            if config.spokes in (7,9):
                spoke(build,corner,"Wheel lips",hub,sign,w*.68,rim*.93,rim*.33,angle+.095,sweep*.85,.046)
        rotor=rim*.81
        wheel_surface(build,corner,"Brake steel",hub,sign,
                      ((w*.28,rim*.263),(w*.24,rotor),(w*.39,rotor),(w*.42,rim*.263)),64)
        for j in range(22):
            angle=tau*j/22.
            az=w*.428
            for row in (.78,.91):
                a=angle+(1.-row)*1.1
                yy=y+rotor*row*cos(a);zz=radius+rotor*row*sin(a)
                points=[(x+sign*az,yy+.0035*cos(phi*tau/8),zz+.0035*sin(phi*tau/8)) for phi in range(8)]
                build.face(corner,"Grille",points)
        spoke(build,brake,"Caliper",hub,sign,w*.46,rotor*1.07,rotor*.75,.35,.08,.23)
    build.finish(group)


def add_cockpit(config, geo, augment=False):
    t=Trim(composite_collection("Cabin instruments and fitments"))
    _,width,height=config.size
    front,back=geo
    cabin_length=max(1.34,front-back)
    space=front-back
    seat_z=back+space*.53
    dash_z=front-.18
    dash_y=height*.672
    rail_y=max(.28,height*.283)
    sit_y=rail_y+.065
    steering_x=width*.205
    steering_y=dash_y-.069
    steering_z=dash_z-.185
    if not augment:
        t.box("Cabin carpet",(0,rail_y-.04,(front+back)*.5),(width*.751,.083,cabin_length+.35),.032)
        t.box("Cabin graphite",(0,rail_y+.045,back-.08),(width*.749,.258,.108),.027)
        t.box("Soft dash",(0,dash_y,dash_z),(width*.715,.131,.34),.043,-.092)
        t.box("Cabin graphite",(0,dash_y-.143,dash_z+.055),(width*.68,.152,.27),.030)
        t.box("Cabin graphite",(0,rail_y+.085,seat_z+.02),(.246,.179,.92),.033)
        t.box("Soft dash",(0,dash_y-.16,dash_z-.165),(.238,.208,.111),.023)
        t.box("Display face",(0,dash_y-.143,dash_z-.222),(.167,.077,.014),.012)
        for dot in range(6):
            t.box("Gauge print",((dot-2.5)*.021,dash_y-.156,dash_z-.232),(.011,.005,.003),.001)
        t.box("Black leather",(0,sit_y+.103,seat_z+.21),(.063,.093,.074),.021)
        t.box("Satin alloy",(0,sit_y+.138,seat_z+.21),(.054,.025,.060),.012)
        for side in (-1,1):
            t.seat(width*.198*side,sit_y,seat_z,.422 if config.cabin=="touring" else .394,
                   min(.572,height*.447))
            t.box("Cabin graphite",(width*.355*side,dash_y-.147,seat_z),(.082,.20,cabin_length*.77),.022)
            t.box("Satin alloy",(width*.326*side,dash_y-.114,seat_z+.27),(.025,.027,.088),.006)
            t.vent(width*.269*side,dash_y-.015,dash_z-.178,.092,.032)
        for offset in (-.072,.072):
            t.vent(offset,dash_y-.030,dash_z-.177,.106,.037)
        for pedals in (-1,1):
            t.box("Satin alloy",(steering_x+pedals*.054,rail_y+.074,dash_z+.188),(.036,.054,.018),.004,.34)
        if config.cabin=="touring" and cabin_length>1.40:
            t.box("Black leather",(0,rail_y+.036,back+.20),(width*.682,.099,.46),.036,-.1)
            t.box("Black leather",(0,rail_y+.231,back-.054),(width*.683,.346,.106),.037,-.23)
            for x in (-width*.194,width*.194):
                t.box("Seat cloth",(x,rail_y+.431,back-.109),(.229,.123,.082),.028,-.23)
    t.wheel(steering_x,steering_y,steering_z,.156)
    bpy.context.scene["relay_pivot_steering"]=(steering_x,steering_y,steering_z)
    gauges_y=steering_y+.10
    gauges_z=steering_z+.11
    t.box("Soft dash",(steering_x,gauges_y,gauges_z+.014),(.269,.094,.084),.024)
    bpy.context.scene["relay_pivot_speedometer"]=t.dial((steering_x+.053,gauges_y+.009,gauges_z-.029),.043,"speedometer",24)
    bpy.context.scene["relay_pivot_tachometer"]=t.dial((steering_x-.052,gauges_y+.009,gauges_z-.029),.041,"tachometer",24)
    t.fuse()
