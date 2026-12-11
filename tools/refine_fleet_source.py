"""Rework a normalized authoring car in Blender, then bake its game LODs.

The input comes from the source model's coordinate and part calibration. Only
its highest-detail meshes are used. The edited Blender scene is the input
to the final bake and can also be reopened and exported on its own.
"""
from pathlib import Path
import json
import math
import re
import struct
import sys

import bmesh
import bpy
import numpy as np
from mathutils import Matrix, Vector

sys.path.insert(0,str(Path(__file__).resolve().parent))
import export_vehicle

MARK = re.compile(r"logo|badge|emblem|decal|sticker|marking|letter|nameplate|registration|"
                  r"\b(?:ford|mustang|nismo|dodge|hellcat|acura|bugatti|quattro|audi|"
                  r"corvette|toyota|honda|civic|porsche|nissan|tesla|mercedes|supra|"
                  r"chiron|cayman|michelin|brembo|pirelli)\b",re.I)
SHELL = {"body","hood_trim","rear_deck","bumper_front","bumper_rear","skirt_neg","skirt_pos"}
ROOF = {"windshield","window_roof","window_rear","window_side_pos","window_side_neg"}
CHASSIS_FINISH = re.compile(r"^(?:Paint|Carbon|Trim|Black|Coated trim|Chrome|Grille|Window|Undertray|"
                            r"Brushed fins|Polished chrome|Satin alloy|Textured trim)",re.I)
INSTRUMENT_EMISSION = {"Gauge needle","Gauge needles","Gauge print","Gauge ticks","Console readout",
                       "Cluster markings","Cluster needles","Instrument digits","Instrument needle","Display blue"}

def instrument_emission(source):
    with source.open('rb') as stream:
        magic,version,_,length,chunk=struct.unpack('<4sIII4s',stream.read(20))
        if (magic,version,chunk)!=(b'glTF',2,b'JSON'):
            raise ValueError(f'Invalid glTF source {source}')
        data=json.loads(stream.read(length))
    return {m['name']:m['emissiveFactor'] for m in data['materials']
            if m['name'] in INSTRUMENT_EMISSION and 'emissiveTexture' not in m and 'emissiveFactor' in m}

def set_instrument_emission(material, rgb):
    shader=material.node_tree.nodes.get('Principled BSDF')
    shader.inputs['Emission Color'].default_value=(*rgb,1.)
    shader.inputs['Emission Strength'].default_value=1.

def finish(name, rgb, roughness, metallic=0., transmission=0., coat=0.):
    material=bpy.data.materials.new(name)
    material["relay_finish"]=name
    material.diffuse_color=(*rgb,1.)
    material.use_nodes=True
    shader=material.node_tree.nodes.get('Principled BSDF')
    for key,value in {
        'Base Color':(*rgb,1.), 'Roughness':roughness,'Metallic':metallic,
        'Coat Weight':coat,'Coat Roughness':.16,'Transmission Weight':transmission
    }.items():
        shader.inputs[key].default_value=value
    return material

def add_mesh(name, group, material, points, faces, smooth=False):
    mesh=bpy.data.meshes.new(name)
    mesh.from_pydata(points,[],faces)
    mesh.update()
    mesh.materials.append(material)
    if smooth:
        for face in mesh.polygons: face.use_smooth=True
    ob=bpy.data.objects.new(name,mesh)
    ob['relay_group']=group
    bpy.context.collection.objects.link(ob)
    return ob

def uv_patch(name,group,material,fn,nx,ny,reverse=False,smooth=True):
    points=[fn(ix/nx,iy/ny) for iy in range(ny+1) for ix in range(nx+1)]
    stride=nx+1
    faces=[(q,q+1,q+1+stride,q+stride) for iy in range(ny)
           for ix in range(nx) if (q:=iy*stride+ix)>=0]
    if reverse: faces=[face[::-1] for face in faces]
    return add_mesh(name,group,material,points,faces,smooth)

def channel(value):
    return min(1.,max(0.,value))

def smoothstep(value):
    x=channel(value)
    return x*x*(3.-2.*x)

def shift_body(p, spec, index):
    x,z,y=p.x,-p.y,p.z
    length,width,height=(spec[key] for key in ('length','width','height'))
    u,v=z/(length*.5),y/height
    roof=smoothstep((v-.49)/.29)
    nose=smoothstep((u-.34)/.63)
    tail=smoothstep((-u-.28)/.68)
    axle=length*.5-spec['overhang']
    arch=min(abs(z-axle),abs(z-axle+spec['wheelbase']))
    relief=smoothstep((arch-.32)/.33)
    # Alternating roof volumes, shoulders and trailing tapers change silhouettes
    # without moving the hubs or pinching the measured wheel openings.
    side=((index%5)-2)*.028
    x*=1.+side*roof+relief*(.036*math.cos(u*math.pi)+.047*nose-.059*tail)
    y+=height*(.032*math.sin(1.7*u+index*.8)*roof+.037*nose*v-.030*tail*v)
    z+=length*(.019*roof*((index%3)-1)+.018*nose*(v-.5)+.011*tail*(.45-v))
    return Vector((x,-z,y))

def shape_input(obj, spec, index, keep, station):
    group=obj['relay_group']
    bm=bmesh.new()
    bm.from_mesh(obj.data)
    removed=[face for face in bm.faces if face.material_index not in keep]
    if removed:
        bmesh.ops.delete(bm,geom=removed,context='FACES')
    shell=group in SHELL
    if shell or group in ROOF or group.startswith('mirror'):
        for vert in bm.verts:
            if shell and not CHASSIS_FINISH.search(keep.get(vert.link_faces[0].material_index,'') if vert.link_faces else ''):
                continue
            vert.co=shift_body(vert.co,spec,index)
    if shell:
        for sign in (-1,1):
            bmesh.ops.bisect_plane(bm,geom=list(bm.verts)+list(bm.edges)+list(bm.faces),
                                  dist=.0002,plane_co=(0,-sign*station,0),
                                  plane_no=(0,-sign,0),clear_outer=True)
    unused=[vert for vert in bm.verts if not vert.link_faces]
    if unused:
        bmesh.ops.delete(bm,geom=unused,context='VERTS')
    empty=not bm.faces
    if not empty:
        bm.normal_update()
        bm.to_mesh(obj.data)
        obj.data.update()
    bm.free()
    return not empty

def rim_slice(panels, station, sign, width, height):
    points=np.array([tuple(v.co) for o in panels for v in o.data.vertices
                     if abs(v.co.y+sign*station)<.004 and .07<v.co.z<height*.74])
    if len(points)<8:
        return width*.86,height*.14,height*.56
    near=points[np.abs(points[:,0])<width*.44]
    if not len(near): near=points
    return min(width*.995,max(width*.75,2.*abs(points[:,0]).max())),         min(height*.24,max(height*.085,float(np.quantile(near[:,2],.06)))),         min(height*.72,max(height*.47,float(np.quantile(near[:,2],.96))))

def end_panels(spec,index,sign,station,measures,materials):
    w,low,top=measures
    length,height=spec['length'],spec['height']
    is_front=sign==1
    group='bumper_front' if is_front else 'bumper_rear'
    paint,trim,grille,alloy,white,red,reverse = (materials[key] for key in
        ('Paint','Coated trim','Grille','Satin alloy','Daytime ring','Tail lens','Reverse lens'))
    face_width=w*(.78+.036*(index%5))
    rise=top-low
    t0,t1=(.22,.62) if is_front else (.20,.52)
    span=.48+.032*(index%5) if is_front else .41+.025*(index%4)
    opening=(-span,span)
    def end(u,v):
        corners=.096*(1.-v)**3+(.101+.028*(index%4))*v**4
        x=u*face_width*.5*(1.-corners*abs(u)**1.4)
        y=low+rise*v
        rake=.075+.012*(index%5)
        bevel=.065*(1.-v)**5+.037*v**7
        z=sign*length*(.500-(.037+.009*(index%5))*abs(u)**2.1
                         -rake*max(0.,v-.49)-bevel)
        return Vector((x,-z,y))
    def ring(u,v):
        # The beltline blends into the measured shell while the lower corners are radiused.
        return Vector((u*w*.5*(1.-.127*(1.-v)**2-.013*v*v),-sign*(station-.028),
                       low+rise*v))
    for side in (-1,1):
        uv_patch('Outer return',group,paint,lambda u,v:
                 ring(side,v).lerp(end(side,v),smoothstep(u)),12,15,
                 reverse=(sign==side))
    uv_patch('Crown return',group,paint,lambda u,v:
             ring(2.*u-1.,1.).lerp(end(2.*u-1.,1.),smoothstep(v)),28,10,reverse=sign==1)
    uv_patch('Lower return',group,trim,lambda u,v:
             ring(2.*u-1.,0.).lerp(end(2.*u-1.,0.),smoothstep(v)),24,7,reverse=sign==-1)
    def patch(name,material,x0,x1,y0,y1,depth=0.,dest=group,nx=24,ny=8):
        def p(u,v):
            point=end(x0+(x1-x0)*u,y0+(y1-y0)*v)
            point.y-=sign*depth
            return point
        return uv_patch(name,dest,material,p,nx,ny,reverse=not is_front)
    patch('Upper fascia',paint,-1,1,t1,1.)
    if index%3!=1:
        patch('Dark recessed light shelf',trim,-.87,.87,t1+.055,t1+.097,.004,nx=28,ny=3)
    patch('Lower fascia',paint,-1,1,0.,t0)
    patch('Left fascia',paint,-1,opening[0],t0,t1)
    patch('Right fascia',paint,opening[1],1,t0,t1)
    patch('Recessed aperture',materials['Grille inlet'] if is_front else grille,*opening,t0,t1,-.044)
    for side in opening:
        uv_patch('Aperture side',group,trim,lambda u,v:
                 end(side,t0+(t1-t0)*v)+Vector((0,sign*.044*u,0)),5,8,reverse=side*sign>0.)
    for v in (t0,t1):
        uv_patch('Aperture edge',group,trim,lambda u,f:
                 end(opening[0]+(opening[1]-opening[0])*u,v)+Vector((0,sign*.044*f,0.)),
                 22,4,reverse=(v==t0)==is_front)
    for r in range(4+index%4):
        v=t0+.045+r*(t1-t0-.085)/(3+index%4)
        patch('Recessed louvre',alloy if r==2 and index%3==0 else trim,
              opening[0]+.021,opening[1]-.021,v,v+.025,-.031,group,20,2)
    if not is_front:
        plate_y=t0*.27
        patch('Blank number plate recess',trim,-.22,.22,plate_y,t0*.92,.012,group,9,3)
    for side in (-1,1):
        label='neg' if side<0 else 'pos'
        lamp_group=('headlamp_' if is_front else 'taillamp_')+label
        v=.71+.038*(index%4)
        x0=.54-.028*(index%3)
        x1=.88+.021*(index%3)
        x0,x1=sorted((side*x0,side*x1))
        patch('Inset light housing',trim,x0-.018,x1+.018,v-.040,v+.115,.011,lamp_group,14,4)
        for bar in range(2+(index%3==0)):
            lower=v+bar*.038
            delta=.073*(bar%2)
            patch('Individually moulded light guide',white if is_front else red,
                  x0+delta,x1-delta,lower,lower+.018,.016+bar*.001,lamp_group,13,3)
        patch('Inner projector' if is_front else 'Reversing strip',
              materials['Head reflector'] if is_front else reverse,
              x0+.087,x1-.087,v-.032,v-.009,.018,lamp_group,10,2)
    if not is_front and index in {4,7,13,15,19}:
        # A flush active wing or a raised track wing preserves the factory
        # aero package with a redesigned blade and anonymous fittings.
        height=top+(.027 if index==4 else .126+.014*(index%3))
        station_y=-end(0.,1.).y-.097
        half_span=face_width*(.43+.014*(index%3))
        bpy.context.scene['relay_pivot_wing']=(0.,height,-station_y)
        def blade(u,v,top_side):
            x=(2.*u-1.)*half_span
            tip=(2.*u-1.)**2
            y=station_y+(v-.5)*(.185-.045*tip)+.051*tip
            arc=math.sin(v*math.pi)*(.019 if top_side else -.009)
            return Vector((x,y,height+.028*tip+arc-.016*v))
        for top_side in (True,False):
            uv_patch('Sculpted airfoil','wing',materials['Carbon'],lambda u,v:
                     blade(u,v,top_side),32,9,reverse=not top_side)
        for side in (0.,1.):
            uv_patch('Airfoil envelope','wing',materials['Carbon'],lambda u,v:
                     blade(side,u,False).lerp(blade(side,u,True),v),12,2,reverse=bool(side))
            x=(2.*side-1.)*half_span*.53
            for wall in (-1.,1.):
                uv_patch('Wing post','wing_strut',alloy,lambda u,v:
                         (x+.011*wall,station_y+(u-.5)*.081+.048*v,
                          top-.014+(height-top+.018)*v),4,5,reverse=wall<0.)

def band(name, group, material, hub, rings, facets=72):
    points=[]
    for x,radius in rings:
        points.extend((hub.x+x,hub.y+radius*math.cos(2.*math.pi*n/facets),
                       hub.z+radius*math.sin(2.*math.pi*n/facets)) for n in range(facets))
    faces=[]
    for k in range(len(rings)-1):
        for i in range(facets):
            a=k*facets+i
            b=k*facets+(i+1)%facets
            faces.append((a,b,b+facets,a+facets))
    if rings[0][0]>rings[-1][0]:
        faces=[face[::-1] for face in faces]
    return add_mesh(name,group,material,points,faces,True)

def wheels(spec, index, materials):
    axle=spec['length']*.5-spec['overhang']
    for i in range(4):
        a=i//2
        side=1 if i%2 else -1
        radius=spec['radius'][a]
        tread=spec['tread'][a]*.5
        group=f'wheel{i}'
        hub=Vector((side*spec['track'][a]*.5,-(axle-spec['wheelbase']*a),radius))
        bpy.context.scene[f'relay_pivot_{group}']=(hub.x,hub.z,-hub.y)
        bpy.context.scene[f'relay_pivot_brake{i}']=(hub.x,hub.z,-hub.y)
        rim=radius*(.68+.021*(index%5))
        tire_profile=[(-tread*.79,rim),(-tread*.94,rim+.020),(-tread,radius-.033),
                      (-tread*.88,radius-.008),(-tread*.66,radius-.001),(-tread*.35,radius),
                      (-tread*.30,radius-.004),(-tread*.22,radius),(-tread*.04,radius),
                      (0.,radius-.005),(tread*.04,radius),(tread*.22,radius),
                      (tread*.30,radius-.004),(tread*.35,radius),(tread*.66,radius-.001),
                      (tread*.88,radius-.008),(tread,radius-.033),(tread*.94,rim+.020),(tread*.79,rim)]
        band('Unmarked tyre',group,materials['Tire'],hub,tire_profile)
        band('Wheel barrel',group,materials['Wheel barrels'],hub,[(-tread*.8,rim),(tread*.8,rim)])
        band('Bevelled rim lip',group,materials['Wheel lips'],hub,
             [(side*tread*.69,rim),(side*tread*.88,rim-.003),(side*tread*.92,rim-.015),(side*tread*.72,rim-.017)])
        band('Unmarked centre cap',group,materials['Wheel spokes'],hub,
             [(side*tread*.36,rim*.23),(side*tread*.65,rim*.26),(side*tread*.70,rim*.22),
              (side*tread*.70,.001)],36)
        count=5+index%6
        for turn in range(count):
            angle=2.*math.pi*turn/count
            def sp(u,v):
                r=rim*(.20+.765*v)
                theta=angle+.35*(index%4-1.6)*v*v+(u-.5)*(.35-.20*v)
                return hub+Vector((side*tread*(.64+.23*v),math.cos(theta)*r,math.sin(theta)*r))
            uv_patch('Forged spoke',group,materials['Wheel spokes'],sp,4,8,side==1)
        band('Steel rotor',f'brake{i}',materials['Brake steel'],hub,
             [(-.015,rim*.37),(-.015,rim*.81),(.008,rim*.81),(.008,rim*.37)])

def rework(source, revised, out, spec, index):
    instruments=instrument_emission(source)
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.import_scene.gltf(filepath=str(source), import_pack_images=False)
    scene=bpy.context.scene
    mats={}
    def new(name,c,r,m=0.,t=0.,coat=0.):
        mats[name]=finish(name,c,r,m,t,coat)
    new('Paint',tuple(spec['paint']),.245,.49,0.,.94)
    new('Coated trim',(.028,.036,.046),.39,.31)
    new('Grille',(.025,.027,.031),.65,.17)
    new('Grille inlet',(.025,.027,.031),.65,.17)
    new('Satin alloy',(.35,.38,.43),.36,.74)
    new('Window',(.76,.86,.92),.10,0.,.90)
    new('Tire',(.038,.042,.049),.82,.02)
    new('Brake steel',(.37,.40,.45),.35,.86)
    new('Wheel barrels',(.072,.081,.093),.41,.63)
    new('Wheel lips',(.36,.43,.50),.235,.81)
    new('Wheel spokes',(.13,.16,.19),.30,.72)
    new('Daytime ring',(.78,.89,.98),.22,.16)
    new('Head reflector',(.64,.74,.87),.17,.92)
    new('Tail lens',(.52,.018,.012),.25,.17)
    new('Reverse lens',(.67,.74,.83),.22,.32)
    new('Exhaust steel',(.35,.38,.41),.31,.83)
    new('Carbon',(.046,.047,.051),.34,.31,0.,.48)
    originals=list(scene.objects)
    exit_station=spec['length']*.412
    scene['relay_ride']=spec['ride']
    scene['model']=spec['slug']
    scene.name='Apex Relay - '+spec['slug']
    renamed=[]
    for ob in originals:
        name=ob.name
        if not name.startswith('LOD0/') or ob.type!='MESH' or MARK.search(name):
            bpy.data.objects.remove(ob,do_unlink=True)
            continue
        group=name[5:]
        if group.startswith(('wheel','brake','headlamp','taillamp')) or group in ('wing','wing_strut'):
            bpy.data.objects.remove(ob,do_unlink=True)
            continue
        ob['relay_group']=group
        # The calibrated inbox uses the renderer's chassis origin. The
        # editable Blender source sits at ground level, like its wheel rig.
        matrix=Matrix.Translation((0.,0.,spec['ride'])) @ ob.matrix_world
        mesh=ob.data
        if mesh.users>1:
            mesh=ob.data.copy()
            ob.data=mesh
        mesh.transform(matrix)
        ob.parent=None
        ob.matrix_world=Matrix.Identity(4)
        if group.startswith(('steering','speedometer','tachometer')):
            p=matrix.translation
            scene[f'relay_pivot_{group}']=(p.x,p.z,-p.y)
        keep={}
        replaced=[]
        for i,source_material in enumerate(mesh.materials):
            material_name=re.sub(r'\.\d{3}$','',source_material.name) if source_material else 'Coated trim'
            if MARK.search(material_name):
                replaced.append(mats['Coated trim'])
                continue
            keep[i]=material_name
            if material_name.startswith('Paint'):
                material=mats['Paint']
            elif material_name.startswith('Carbon'):
                material=mats['Carbon']
            elif material_name in mats:
                material=mats[material_name]
            else:
                if material_name not in mats:
                    shader=next((node for node in source_material.node_tree.nodes
                                 if node.type=='BSDF_PRINCIPLED'),None) if source_material and source_material.node_tree else None
                    color=tuple(shader.inputs['Base Color'].default_value[:3]) if shader else (.11,.13,.16)
                    roughness=shader.inputs['Roughness'].default_value if shader else .57
                    metallic=shader.inputs['Metallic'].default_value if shader else .1
                    new(material_name,color,roughness,metallic)
                    if material_name in instruments:
                        set_instrument_emission(mats[material_name],instruments[material_name])
                material=mats[material_name]
            replaced.append(material)
        if not keep or not shape_input(ob,spec,index,keep,exit_station):
            bpy.data.objects.remove(ob,do_unlink=True)
            continue
        for i,material in enumerate(replaced):
            mesh.materials[i]=material
        renamed.append((ob,group))
    for i,(ob,group) in enumerate(renamed):
        ob.name=f'{group}-{i:03}'
        ob.data.name=ob.name
    # Remove imported image and material data so the editable source contains
    # only the neutral finishes, including inside the cabin and on the brakes.
    for image in list(bpy.data.images):
        bpy.data.images.remove(image,do_unlink=True)
    for material in list(bpy.data.materials):
        if material not in mats.values():
            bpy.data.materials.remove(material,do_unlink=True)
    panels=[ob for ob,group in renamed if group in SHELL]
    for sign in (1,-1):
        end_panels(spec,index,sign,exit_station,
                   rim_slice(panels,exit_station,sign,spec['width'],spec['height']),mats)
    wheels(spec,index,mats)
    bpy.ops.outliner.orphans_purge(do_local_ids=True,do_linked_ids=True,do_recursive=True)
    revised.parent.mkdir(parents=True,exist_ok=True)
    bpy.context.preferences.filepaths.save_version=0
    bpy.ops.wm.save_as_mainfile(filepath=str(revised),compress=True)
    bpy.ops.wm.open_mainfile(filepath=str(revised),load_ui=False,use_scripts=False)
    bpy.context.view_layer.update()
    export_vehicle.export(out)

if __name__=='__main__':
    p, authoring, output, index=sys.argv[sys.argv.index('--')+1:]
    i=int(index)
    fleet=json.loads(Path(__file__).with_name('fleet_dimensions.json').read_text())
    rework(Path(p),Path(authoring),Path(output),fleet[i],i)
