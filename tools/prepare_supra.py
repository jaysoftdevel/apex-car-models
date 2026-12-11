"""Repair the supplied A90 maps, preserve its rig, and prepare its cockpit displays."""

from math import cos, pi, sin
from pathlib import Path
import sys

import bpy
from mathutils import Matrix, Vector
import numpy as np
from PIL import Image, ImageDraw, ImageFont
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components

sys.path.insert(0,str(Path(__file__).resolve().parent))
from export_gtr import read, source_positions
from prepare_audi import image, principled
from prepare_corvette import thin_pane


NAME = "Toyota GR Supra MKV"
RIDE = .520
FRONT_WHEEL_Y, BACK_WHEEL_Y = -1.36150, 1.22709
SIDE_SCALE = 1.854/1.89254
LENGTH_SCALE = 2.470/(BACK_WHEEL_Y-FRONT_WHEEL_Y)
FLOOR = -.0009
HEIGHT_SCALE = 1.292/(1.29131-FLOOR)
BOOT_SHIFT = -1.2315/LENGTH_SCALE - FRONT_WHEEL_Y
NORMALIZE = Matrix.Diagonal((SIDE_SCALE,LENGTH_SCALE,HEIGHT_SCALE,1.)) @ Matrix.Translation((0.,BOOT_SHIFT,-FLOOR))
SPEED_DIGIT_U = (.120,.201,.282)
SPEED_V = .435
TACH_U, TACH_V = .641,.494
TACH_RADIUS = .030


def alpha_image(name, source):
    rgba = np.asarray(source.convert("RGBA"),dtype=np.float32)[::-1]/255.
    width,height = source.size
    result = bpy.data.images.new(name,width,height,alpha=True)
    result.pixels.foreach_set(np.ascontiguousarray(rgba).ravel())
    result.pack()
    result.filepath_raw = "//textures/"+name+".png"
    return result


def rgb_image(name, source):
    return image(name,np.asarray(source.convert("RGB"),dtype=np.float32)[::-1]/255.)


def finish_tex(material, shader, key, sample):
    tree = material.node_tree
    tex = tree.nodes.new("ShaderNodeTexImage")
    tex.image = sample
    tree.links.new(tex.outputs["Color"],shader.inputs[key])
    return tex


def grained(normal_name, relief, strength):
    dx = (np.roll(relief,1,1)-np.roll(relief,-1,1))*strength
    dy = (np.roll(relief,1,0)-np.roll(relief,-1,0))*strength
    normal = np.stack((dx,dy,np.ones_like(dx)),axis=-1)
    normal /= np.linalg.norm(normal,axis=-1,keepdims=True)
    return image(normal_name,normal*.5+.5,data=True)


def wrap_tire_grain():
    # The source supplies tread geometry but leaves the wheel UVs at zero.
    unwrapped = set()
    for obj in bpy.context.scene.objects:
        if not obj.name.startswith("MKV.Wheel.") or obj.data in unwrapped:
            continue
        mesh = obj.data
        slot = next(i for i, material in enumerate(mesh.materials) if material.name=="MKV.Tire")
        positions = source_positions(obj,mesh)
        center = (positions.min(0)+positions.max(0))*.5
        transverse,along,height = (positions-center).T
        angle = np.arctan2(height,-along)/(2.*pi)+.5
        across = 3.8*transverse+1.65*np.hypot(height,along)
        layer = mesh.uv_layers.active or mesh.uv_layers.new(name="Wheel finish")
        uv = read(layer.data,"uv",2)
        for face in mesh.polygons:
            if face.material_index!=slot:
                continue
            vertices = np.asarray(face.vertices,dtype=int)
            around = angle[vertices].copy()
            if np.ptp(around)>.5:
                around[around<.5] += 1.
            uv[list(face.loop_indices)] = np.column_stack((4.*around,1.-across[vertices]))
        layer.data.foreach_set("uv",uv.ravel())
        unwrapped.add(mesh)


def trim_maps():
    axis=np.arange(512,dtype=np.float32)/512.
    u,v=np.meshgrid(axis,axis)
    rng=np.random.default_rng(907)
    soft=rng.normal(0.,.019,u.shape)
    yarn=np.cos(2.*pi*(12.*u+11.*v))**18
    coarse=np.cos(2.*pi*32.*u)*np.sin(2.*pi*32.*v)
    cross=(np.floor(u*12.)+np.floor(v*12.))%4<2
    thread=np.where(cross,np.cos(2.*pi*96.*u),np.cos(2.*pi*96.*v))
    twill=.7*thread+.4*cross
    cloth_color = image("Supra Alcantara color",np.repeat((.234+soft*.39+.017*yarn)[:,:,None],3,axis=-1))
    carpet = image("Supra carpet color",np.repeat((.181+soft*.85+.018*coarse)[:,:,None],3,axis=-1))
    leather = grained("Supra leather normal",soft*.52+coarse*.03,.81)
    nap = grained("Supra Alcantara normal",soft*.67+yarn*.049,.84)
    carbon = image("Supra carbon color",np.repeat((.188+.036*twill)[:,:,None],3,axis=-1))
    carbon_normal = grained("Supra carbon normal",.056*twill,.60)
    tire = grained("Supra tire grain",.30*soft+.026*np.cos(2.*pi*(7.*u+43.*v)),.70)
    materials=[
        ("MKV.Alcantara",(.053,.056,.060),.81,.035,cloth_color,nap),
        ("MKV.Carpet",(.034,.036,.039),.88,.0,carpet,nap),
        ("MKV.Leather",(.056,.060,.065),.50,.045,None,leather),
        ("MKV.CarbonFiber",(.044,.045,.049),.36,.40,carbon,carbon_normal),
        ("MKV.Tire",(.033,.035,.038),.83,.03,None,tire),
    ]
    for name,color,rough,metal,base,normal in materials:
        material=bpy.data.materials.get(name) or bpy.data.materials.new(name)
        shader=principled(material,color,rough,metal)
        if base:
            finish_tex(material,shader,"Base Color",base)
        normal_map=material.node_tree.nodes.new("ShaderNodeNormalMap")
        normal_map.inputs["Strength"].default_value=.55
        tex=material.node_tree.nodes.new("ShaderNodeTexImage")
        tex.image=normal
        material.node_tree.links.new(tex.outputs["Color"],normal_map.inputs["Color"])
        material.node_tree.links.new(normal_map.outputs["Normal"],shader.inputs["Normal"])
        if name=="MKV.CarbonFiber":
            shader.inputs["Coat Weight"].default_value=.89
            shader.inputs["Coat Roughness"].default_value=.144
    wing=bpy.data.objects["MKV.Wing"]
    for i,slot in enumerate(wing.material_slots):
        if slot.material.name=="MKV.BlackGloss":
            wing.data.materials[i]=bpy.data.materials["MKV.CarbonFiber"]


def text_at(draw, xy, content, size, color, anchor="mm"):
    draw.text(xy,content,font=ImageFont.load_default(size=size),fill=color,anchor=anchor)


def display_maps():
    # Draw at double resolution before reducing the textures for sharp labels.
    cluster=Image.new("RGB",(1024,512),(5,11,17))
    d=ImageDraw.Draw(cluster)
    d.rounded_rectangle((56,81,967,456),30,fill=(11,20,27),outline=(72,92,102),width=4)
    d.rounded_rectangle((92,142,337,355),22,fill=(8,15,21),outline=(39,61,72),width=3)
    text_at(d,(213,119),"SPEED",29,(169,201,211))
    text_at(d,(211,339),"KM/H",25,(149,186,202))
    x,y=TACH_U*1024,(1.-TACH_V)*512
    radius=168
    d.ellipse((x-radius-12,y-radius-12,x+radius+12,y+radius+12),fill=(6,11,17),outline=(46,73,86),width=5)
    d.arc((x-radius,y-radius,x+radius,y+radius),46,315,fill=(97,158,181),width=3)
    for i in range(33):
        a=(-.25+1.5*i/32.)*pi
        scale=23 if i%4==0 else 11
        c=(246,91,77) if i>=26 else (167,207,218)
        d.line((x-cos(a)*(radius-8),y-sin(a)*(radius-8),x-cos(a)*(radius-8-scale),
                y-sin(a)*(radius-8-scale)),fill=c,width=6 if i%4==0 else 3)
        if i%4==0:
            text_at(d,(x-cos(a)*111,y-sin(a)*111),str(i//4),25,c)
    text_at(d,(x,y+53),"RPM × 1000",22,(97,157,179))
    d.line((376,390,924,390),fill=(41,75,92),width=3)
    text_at(d,(486,419),"TRACTION",22,(132,192,209))
    text_at(d,(756,419),"NORMAL",22,(178,220,229))
    for pos,color in ((934,(65,188,135)),(387,(239,102,79))):
        d.ellipse((pos-5,416,pos+5,426),fill=color)

    monitor=Image.new("RGB",(1024,576),(5,11,18))
    d=ImageDraw.Draw(monitor)
    d.rounded_rectangle((49,43,971,527),29,fill=(9,22,32),outline=(54,93,106),width=4)
    d.line((62,122,958,122),fill=(112,166,184),width=3)
    text_at(d,(86,83),"NAVIGATION",32,(209,229,232),"lm")
    text_at(d,(913,83),"N",30,(178,217,225))
    d.rounded_rectangle((79,146,737,491),16,fill=(13,38,47),outline=(53,104,121),width=3)
    for x0 in range(127,699,83):
        d.line((x0,163,x0+44,474),fill=(34,71,84),width=4)
    for y0 in range(172,475,65):
        d.line((94,y0,713,y0+16),fill=(34,71,84),width=4)
    for poly in [
        [(109,385),(190,386),(277,308),(392,305),(486,236),(639,206),(712,205)],
        [(180,465),(265,391),(361,376),(460,291),(569,288),(642,222),(692,180)],
        [(185,166),(212,231),(344,239),(413,305),(451,365),(515,475)],
    ]:
        d.line(poly,fill=(85,129,145),width=11,joint="curve")
        d.line(poly,fill=(49,84,108),width=4,joint="curve")
    d.line([(263,392),(360,376),(460,291),(544,288)],fill=(64,207,225),width=8,joint="curve")
    d.polygon([(470,278),(483,296),(458,292)],fill=(224,243,243))
    text_at(d,(839,202),"ROUTE",30,(111,184,203))
    text_at(d,(842,253),"CITY",34,(220,236,237))
    text_at(d,(842,397),"GUIDANCE",24,(111,184,203))
    d.line((773,341,929,341),fill=(54,99,114),width=3)
    for i in range(3):
        d.ellipse((817+24*i,440,824+24*i,447),fill=(106,157,177))

    climate=Image.new("RGB",(512,96),(5,10,14))
    d=ImageDraw.Draw(climate)
    for center,icon in [(83,"21°"),(254,"AUTO"),(421,"21°")]:
        text_at(d,(center,50),icon,45,(166,214,220))
    d.line((18,85,493,85),fill=(61,112,130),width=2)

    return {name:rgb_image(label,source) for name,label,source in (
        ("MKV.Cluster","Supra instrument face",cluster),("MKV.Monitor","Supra navigation screen",monitor),
        ("MKV.Screen","Supra climate display",climate))}


def switch_labels(objects):
    labels=("SET","MODE","LIM","+","–","AUTO","A/C","OFF","MAX","1","2","3")
    sheet=Image.new("RGBA",(768,128))
    d=ImageDraw.Draw(sheet)
    for i,label in enumerate(labels):
        text_at(d,((i%6)*128+64,(i//6)*64+34),label,27,(220,231,236,255))
    sample=alpha_image("Supra control markings",sheet)
    material=bpy.data.materials["MKV.Badges"]
    shader=principled(material,(.72,.80,.85),.50,.14)
    tex=finish_tex(material,shader,"Base Color",sample)
    material.node_tree.links.new(tex.outputs["Alpha"],shader.inputs["Alpha"])
    for obj in objects:
        mesh=obj.data
        if not any(slot.material==material for slot in obj.material_slots):
            continue
        slot=next(i for i,s in enumerate(obj.material_slots) if s.material==material)
        slots=read(mesh.polygons,"material_index",1,np.int32).ravel()
        lengths=read(mesh.polygons,"loop_total",1,np.int32).ravel()
        loops=np.flatnonzero(np.repeat(slots==slot,lengths))
        layer=mesh.uv_layers.active
        if layer is None or not len(loops): continue
        uv=read(layer.data,"uv",2)
        index=read(mesh.loops,"vertex_index",1,np.int32).ravel()[loops]
        vt=np.unique(index)
        edges=read(mesh.edges,"vertices",2,np.int32)
        edges=edges[np.all(np.isin(edges,vt),axis=1)]
        _,groups=connected_components(coo_matrix((np.ones(len(edges),np.int8),edges.T),
                                      shape=(len(mesh.vertices),len(mesh.vertices))).tocsr(),directed=False)
        for k,g in enumerate(np.unique(groups[index])):
            inds=loops[groups[index]==g]
            lo,hi=uv[inds].min(0),uv[inds].max(0)
            local=np.clip((uv[inds]-lo)/np.maximum(hi-lo,1e-5),0.,1.)
            i=k%len(labels)
            uv[inds]=(np.array([i%6,1-i//6])+local)/np.array([6,2])
        layer.data.foreach_set("uv",np.asarray(uv,dtype=np.float32).ravel())


def screen_coordinates(scene,u,v,offset=0.):
    xmin,xmax,zmin,zmax=scene["supra_cluster_rect"]
    ax,az,middle=scene["supra_cluster_plane"]
    x=xmax-u*(xmax-xmin)
    z=zmin+v*(zmax-zmin)
    return (x,ax*x+az*z+middle+offset,z)


def place_displays(scene):
    dash=bpy.data.objects["MKV.Dash"]
    mesh=dash.data
    world=source_positions(dash,mesh)
    loopverts=read(mesh.loops,"vertex_index",1,np.int32).ravel()
    output=display_maps()
    names=[s.material.name for s in dash.material_slots]
    screen_id=names.index("MKV.Screen")
    monitor_id=names.index("MKV.Monitor")
    cluster_faces=[f for f in mesh.polygons if f.material_index==screen_id and world[list(f.vertices),0].mean()<-.20]
    assert cluster_faces
    cluster=bpy.data.materials.new("MKV.Cluster")
    mesh.materials.append(cluster)
    cluster_id=len(mesh.materials)-1
    for face in cluster_faces:
        face.material_index=cluster_id
    by_id={cluster_id:"MKV.Cluster",screen_id:"MKV.Screen",monitor_id:"MKV.Monitor"}
    uv=read(mesh.uv_layers.active.data,"uv",2)
    for slot,name in by_id.items():
        loops=np.array([i for f in mesh.polygons if f.material_index==slot for i in f.loop_indices],dtype=int)
        p=world[loopverts[loops]]
        lo,hi=p.min(0),p.max(0)
        uv[loops]=np.column_stack(((hi[0]-p[:,0])/(hi[0]-lo[0]),(p[:,2]-lo[2])/(hi[2]-lo[2])))
        if slot==cluster_id:
            plane=np.column_stack((p[:,0],p[:,2],np.ones(len(p))))
            scene["supra_cluster_rect"]=[float(lo[0]),float(hi[0]),float(lo[2]),float(hi[2])]
            scene["supra_cluster_plane"]=np.linalg.lstsq(plane,p[:,1],rcond=None)[0].tolist()
        material=bpy.data.materials[name]
        shader=principled(material,(.03,.047,.061),.31,.10)
        tex=finish_tex(material,shader,"Base Color",output[name])
        material.node_tree.links.new(tex.outputs["Color"],shader.inputs["Emission Color"])
        shader.inputs["Emission Strength"].default_value=.70
    mesh.uv_layers.active.data.foreach_set("uv",uv.ravel())


def speed_rectangles(digit):
    center=SPEED_DIGIT_U[digit]
    wide=.027
    tall=.105
    thick=.012
    for span in (-1,0,1):
        cy=SPEED_V+span*tall
        yield center-wide,cy-thick,center+wide,cy+thick
    for side in (-1,1):
        x=center+side*(wide+.0048)
        for offset in (-1,1):
            cy=SPEED_V+offset*tall*.5
            yield x-.0068,cy-.039,x+.0068,cy+.039


def add_instrument_marks(scene):
    collection=bpy.data.collections.new("Instrument animation")
    scene.collection.children.link(collection)
    numeral=bpy.data.materials.new("Supra speed display")
    needle=bpy.data.materials.new("Supra tachometer needle")
    for mat,color in [(numeral,(.62,.82,.91)),(needle,(.78,.057,.032))]:
        shader=principled(mat,color,.38,.04)
        shader.inputs["Emission Color"].default_value=(*color,1.)
        shader.inputs["Emission Strength"].default_value=.73
    points=[]
    faces=[]
    # Preview the stopped reading in Blender. The export builds its active segments.
    for i,rect in enumerate(speed_rectangles(2)):
        if i==1: continue
        x1,y1,x2,y2=rect
        face=tuple(range(len(points),len(points)+4))
        points.extend(screen_coordinates(scene,u,v,.0028) for u,v in [(x1,y1),(x2,y1),(x2,y2),(x1,y2)])
        faces.append(face)
    base=bpy.data.meshes.new("Supra stopped speed display")
    base.from_pydata(points,[],faces)
    display=bpy.data.objects.new(base.name,base)
    base.materials.append(numeral)
    collection.objects.link(display)
    display["preview_only"]=True
    x,y,z=screen_coordinates(scene,TACH_U,TACH_V,.004)
    # Position shown in Blender when the engine is at rest.
    angle=-pi/4.
    end=(x+cos(angle)*TACH_RADIUS,y,z+sin(angle)*TACH_RADIUS)
    vertices=[(x,y+.0003,z-.00135),(x,y+.0003,z+.00135),
              (end[0],end[1],end[2]+.0007),(end[0],end[1],end[2]-.0007)]
    data=bpy.data.meshes.new("Supra parked tachometer needle")
    data.from_pydata(vertices,[],[(0,1,2,3)])
    data.materials.append(needle)
    obj=bpy.data.objects.new(data.name,data)
    collection.objects.link(obj)
    obj["preview_only"]=True


def prepare(path):
    scene=bpy.context.scene
    rig=bpy.data.objects["MKV.Rig"]
    assert rig.type=="ARMATURE" and "MKV.Wheel.Ft.L" in scene.objects
    scene.frame_set(1)
    rig.matrix_world=NORMALIZE@rig.matrix_world
    for obj in list(bpy.data.objects):
        if obj.type in {"CAMERA","LIGHT"}:
            bpy.data.objects.remove(obj,do_unlink=True)
    bpy.context.view_layer.update()
    front=bpy.data.objects["MKV.Wheel.Ft.L"].matrix_world.translation.y
    rear=bpy.data.objects["MKV.Wheel.Bk.L"].matrix_world.translation.y
    assert abs(rear-front-2.470)<.003,(front,rear)
    trim_maps()
    wrap_tire_grain()
    switch_labels([o for o in scene.objects if o.type=="MESH"])
    place_displays(scene)
    add_instrument_marks(scene)
    thin_pane("MKV.Window",(.90,.935,.96),.11)
    thin_pane("MKV.HeadlightGlass",(.91,.947,.97),.17)
    thin_pane("MKV.TaillightGlass",(.87,.41,.38),.21)
    bpy.ops.object.select_all(action="DESELECT")
    scene.name=NAME
    scene.camera=None
    scene.world=bpy.data.worlds.new("Neutral vehicle world")
    scene.world.color=(.18,.18,.18)
    if scene.node_tree:
        scene.node_tree.nodes.clear()
    scene.use_nodes=False
    scene.render.film_transparent=True
    scene.render.filepath="//"
    scene["model"]=NAME
    scene["wheelbase_m"]=2.470
    scene["source_trim"]="Supplied splitter and fixed wing, calibrated to 2020 GR Supra 3.0"
    for screen in bpy.data.screens:
        for area in screen.areas:
            if area.type=="VIEW_3D":
                space=area.spaces.active
                space.shading.type="MATERIAL"
                space.overlay.show_overlays=False
                if space.region_3d:
                    space.region_3d.view_location=(0,0,.61)
                    space.region_3d.view_rotation=Vector((4.55,4.90,-1.69)).to_track_quat("-Z","Y")
                    space.region_3d.view_distance=7.6
                    space.region_3d.view_perspective="PERSP"
    for ids in (bpy.data.images,bpy.data.materials,bpy.data.meshes,bpy.data.worlds,bpy.data.cameras,bpy.data.lights,bpy.data.node_groups):
        for item in ids: item.use_fake_user=False
    bpy.data.orphans_purge(do_local_ids=True,do_linked_ids=True,do_recursive=True)
    assert all(o.type in {"MESH","ARMATURE","EMPTY"} for o in scene.objects)
    assert all(img.packed_file for img in bpy.data.images if img.source!="VIEWER")
    bpy.context.preferences.filepaths.save_version=0
    bpy.ops.wm.save_as_mainfile(filepath=str(path),compress=True)
    print(f"{NAME}: {sum(o.type=='MESH' for o in scene.objects)} meshes, "
          f"{sum(bool(i.packed_file) for i in bpy.data.images)} packed images and an editable rig")


if __name__=="__main__":
    prepare(Path(sys.argv[sys.argv.index("--")+1]).resolve())
