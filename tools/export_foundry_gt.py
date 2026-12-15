"""Build the three rigid runtime LODs from the Foundry GT studio Blender model.

blender -b car-assets/authoring/foundry-gt.blend --disable-autoexec \
  --python-exit-code 1 --python apex-car-models/tools/export_foundry_gt.py -- \
  car-assets/assets/vehicles/foundry-gt.glb
"""

from collections import defaultdict
from pathlib import Path
import sys

import bpy
from mathutils import Matrix, Vector
from mathutils.bvhtree import BVHTree
import numpy as np
from scipy.spatial import cKDTree

sys.path.insert(0, str(Path(__file__).resolve().parent))
from export_gtr import read
from export_mustang import Glb
from export_vehicle import apply_tread_uv, planar_uv
from fleet_mesh import Part, save_parts


# The studio model faces -Y with Z up from the ground.
# Runtime rigid parts face +Z with Y up from the chassis. +X is driver's left.
RIDE = .474
STATION = -.067014575
AXIS = Matrix(((1., 0., 0., 0.), (0., 0., 1., -RIDE), (0., -1., 0., STATION), (0., 0., 0., 1.)))
STEERING_X = .379080
COCKPIT_CONTROLS = ("steering ", "shift paddle", "wheel boss", "digital dash",
                    "dash shift led", "carbon instrument hood", "foundry telemetry", "footwell pedal")
SHELL = "Continuous coachwork · bonnet, quarters and flanks"
SIDE_SUFFIX = {"Left": "neg", "Right": "pos"}
LOD = {
    "shell": (.073, .034, .014),
    "surface": (.215, .100, .041),
    "glazing": (.26, .105, .042),
    "optics": (.23, .102, .042),
    "wheel": (.29, .137, .061),
    "cabin": (.40, .18, .066),
    "engine": (.245, .104, .039),
    "duct": (.055, .024, .010),
    "screen": (.48, .215, .075),
    "hardware": (.36, .129, 0.),
}


def position(points):
    output = points[..., [0, 2, 1]] * (1., 1., -1.)
    return np.float32(output + (0., -RIDE, STATION))


def coordinate(point):
    return AXIS @ Vector(point)


def steering_pivot():
    return list(coordinate((STEERING_X, -.528, .679968)))


def position_cockpit_control(name, triangles):
    # Move the studio model's right-hand controls together into the left seat.
    # A translation keeps the molded pieces, paddles and display text oriented.
    if name.lower().startswith(COCKPIT_CONTROLS):
        triangles[:, :, 0] += 2. * STEERING_X


def object_triangles(obj, graph):
    world = np.float32(obj.matrix_world)
    derived = obj.evaluated_get(graph)
    mesh = derived.to_mesh(preserve_all_data_layers=True, depsgraph=graph)
    try:
        mesh.calc_loop_triangles()
        coords = read(mesh.vertices, 'co', 3) @ world[:3, :3].T + world[:3, 3]
        loops = read(mesh.loops, 'vertex_index', 1, np.int32).ravel()
        normal = read(mesh.corner_normals, 'vector', 3) @ np.linalg.inv(world[:3, :3])
        normal = normal[:, [0, 2, 1]] * (1., 1., -1.)
        normal /= np.maximum(np.linalg.norm(normal, axis=1, keepdims=True), 1e-8)
        corners = np.float32(np.column_stack((position(coords)[loops], normal, np.zeros((len(loops), 2)))))
        triangles = read(mesh.loop_triangles, 'loops', 3, np.int32)
        slots = read(mesh.loop_triangles, 'material_index', 1, np.int32).ravel()
        if np.linalg.det(world[:3, :3]) < 0:
            triangles = triangles[:, [0, 2, 1]]
        result = corners[triangles]
        actual_indices = loops[triangles]
        return result, slots, actual_indices
    finally:
        derived.to_mesh_clear()


def oncoming_surface(triangles, outward):
    unit = np.asarray(outward)
    positions = triangles[:, :, :3]
    n = np.cross(positions[:, 1] - positions[:, 0], positions[:, 2] - positions[:, 0])
    return (n @ unit) > np.linalg.norm(n, axis=1) * .03


def classified(obj, source, division):
    """Use named authoring pieces rather than dimensions to identify moving hardware."""
    name = obj.name.lower()
    tokens = name.split()
    side = SIDE_SUFFIX.get(obj.name.split()[0], 'neg')
    if division == '06':
        wheel = (0 if tokens[1] == 'front' else 2) + (tokens[0] == 'right')
        if 'tire' in name or 'sidewall' in name:
            return f'wheel{wheel}', 'Tire', 'wheel'
        if 'caliper' in name:
            return f'brake{wheel}', 'Caliper', 'wheel'
        if 'rotor' in name or 'brake disc' in name:
            return f'wheel{wheel}', 'Brake steel' if 'brake disc' in name else 'Brake drill recess', 'wheel'
        if 'captive nut' in name or 'hub pin' in name:
            return f'wheel{wheel}', 'Wheel lips', 'wheel'
        return f'wheel{wheel}', 'Wheel lips' if 'barrel' in name or 'outer bead' in name else 'Wheel spokes', 'wheel'
    if division == '07':
        finishes = {'graphite': 'Engine graphite', 'braided': 'Engine hose',
                    'reinforced': 'Engine hose', 'bronze': 'Engine cam covers',
                    'anodized coolant': 'Engine fittings', 'titanium': 'Heatshield alloy',
                    'ivory': 'Engine lettering'}
        finish = next((value for key, value in finishes.items() if key in source.lower()), 'Engine casting')
        small = any(term in name for term in ('fastener', 'hex bolt', 'stud', 'screw', 'rib cap'))
        return 'engine_bay', finish, 'hardware' if small else 'engine'

    finish = next((value for key, value in {
        '01': 'Paint', '02': 'Carbon', '04': 'Weather seal', '05': 'Wheel well liner',
        '06': 'Graphite trim', '07': 'Machined alloy', '08': 'Perforated grille',
        '09': 'Optical reflector', '10': 'Registration light', '11': 'Tail lens',
        '12': 'Window', '13': 'Seat cloth', '14': 'Harness', '15': 'Brake steel',
        '16': 'Caliper', '17': 'Amber reflector', '18': 'Dash display',
        '19': 'Cabin carpet', '20': 'Black leather',
    }.items() if source.startswith(key+' · ')), {
        'Carbon aero · satin scuff-resistant finish': 'Carbon matte',
        'Rear registration plate · satin ceramic': 'Registration plate',
        'Front intake · smooth graphite composite': 'Grille inlet',
        'Front intake · satin perforated alloy': 'Intake grille',
        'Exhaust cage · satin heatshield alloy': 'Heatshield alloy',
        'Hard-coated clear endurance lamp lens': 'Head cover',
        'Headlamp cover · molded clear polycarbonate': 'Head cover',
        'Hood extractor interiors · matte graphite composite': 'Hood duct',
        'Side intake · dark graphite, low sheen': 'Grille inlet',
        'Rear quarter intake · sealed and faired carbon': 'Carbon matte',
    }.get(source, 'Graphite trim'))
    if 'headlight' in name or 'projector ' in name:
        if 'white light guide' in name or 'headlight projector' in name:
            finish = 'Head projector'
        elif finish != 'Head cover':
            finish = 'Optical liner'
        detail = 'glazing' if finish == 'Head cover' else 'optics'
        return 'headlamp_' + side, finish, detail
    if 'rear lamp housing' in name or 'segmented red lamp' in name:
        return 'taillamp_'+side, 'Optical liner' if 'housing' in name else 'Tail lens', 'optics'
    if 'rear side reflector' in name:
        return 'bumper_rear', finish, 'hardware'
    if 'rear fog lamp' in name:
        return 'bumper_rear', finish, 'optics'
    if finish == 'Window':
        group = 'windshield' if 'windshield' in name else 'window_rear' if 'backlight' in name else 'window_side_'+side
        return group, finish, 'glazing'
    if 'mirror' in name:
        finish='Mirror' if name.endswith('reverse view mirror') else 'Paint' if finish=='Paint' else 'Graphite trim'
        return 'mirror_'+side, finish, 'surface'
    if division == '05':
        steering = name.startswith(('steering ', 'shift paddle', 'wheel boss'))
        if steering and ('alcantara rim' in name):
            finish = 'Steering rim'
        elif finish=='Seat cloth' and not any(word in name for word in ('seat','bolster','head restraint')):
            finish='Soft dash'
        elif steering and finish not in {'Harness','Machined alloy'}:
            finish='Cabin graphite'
        elif not steering and finish in {'Weather seal','Wheel well liner','Graphite trim','Perforated grille','Carbon','Amber reflector'}:
            finish='Cabin graphite'
        return 'steering' if steering else 'cabin', finish, 'cabin'
    if 'diagonal wheelhouse extractor' in name:
        return 'body', finish, 'duct' if 'formed duct' in name else 'surface'
    if 'inner bonnet extractor' in name:
        return 'hood_trim', finish, 'duct' if 'formed duct' in name else 'surface'
    if ('hood ' in name and ('fastener' in name or 'outlet' in name)
            or 'bonnet' in name or 'fastener latch' in name):
        return 'hood_trim', finish, 'surface'
    if 'carbon rocker' in name or 'integrated carbon skirts' in name:
        return 'skirt_'+side, finish, 'surface'
    if 'wing' in name and 'winglet' not in name:
        group = 'wing_strut' if any(term in name for term in ('upright','pedestal','base fastener')) else 'wing'
        if finish=='Machined alloy':
            return group,finish,'hardware'
        finish='Carbon matte' if group=='wing_strut' else finish
        return group, finish, 'surface'
    if 'titanium pipe' in name:
        return 'exhaust', 'Exhaust metal' if finish=='Machined alloy' else 'Exhaust bore', 'surface'
    if 'exhaust' in name or 'rear bumper' in name or 'diffuser' in name or 'registration' in name or 'plate spacer' in name:
        return 'bumper_rear', finish, 'surface'
    if any(term in name for term in ('front cooling intake', 'front brake inlet', 'center coolant inlet',
                                    'front canard', 'winglet', 'splitter')):
        budget = ('screen' if 'screen' in name else 'duct'
                  if 'throat' in name or 'formed duct' in name else 'surface')
        return 'bumper_front', finish, budget
    if 'side intake' in name or 'shoulder intake' in name:
        return 'body', finish, 'duct' if 'duct' in name or 'ramp' in name else 'surface'
    return 'body', finish, 'surface'


def register(glb, name, source):
    shader = source.node_tree.nodes.get('Principled BSDF') if source and source.node_tree else None
    color = tuple(shader.inputs['Base Color'].default_value[:3]) if shader else (.035, .043, .048)
    rough = shader.inputs['Roughness'].default_value if shader else .27
    metal = shader.inputs['Metallic'].default_value if shader else .1
    pbr = {'baseColorFactor': [*color, 1.], 'roughnessFactor': max(.04, rough), 'metallicFactor': metal}
    entry={'name':name,'pbrMetallicRoughness':pbr}
    coat=shader.inputs['Coat Weight'].default_value if shader else 0.
    if coat>.02:
        entry['extensions']={'KHR_materials_clearcoat': {'clearcoatFactor':coat,
                            'clearcoatRoughnessFactor':shader.inputs['Coat Roughness'].default_value}}
    if name in {'Window','Head cover','Tail cover'}:
        transparent={'Window':.92,'Head cover':.95,'Tail cover':.78}[name]
        entry['extensions']={'KHR_materials_transmission':{'transmissionFactor':transparent},
                             'KHR_materials_ior':{'ior':1.49}}
        entry['doubleSided']=True
    if name=='Window':
        pbr['baseColorFactor'][:3]=(.19,.23,.27)
    elif name=='Head cover':
        pbr['baseColorFactor'][:3]=(.29,.33,.36)
    elif name=='Coachwork seam':
        pbr.update(baseColorFactor=[.027,.017,.011,1.],roughnessFactor=.48,metallicFactor=.12)
    if name=='Caliper':
        pbr.update(baseColorFactor=[.48,.105,.017,1.],roughnessFactor=.235,metallicFactor=.15)
    if name in {'Intake grille','Perforated grille'}:
        entry['doubleSided']=True
    if name in {'Indicator lens','Reverse lens','Tail cover'}:
        colors={'Indicator lens':(.49,.153,.015),'Reverse lens':(.47,.51,.55),'Tail cover':(.44,.07,.07)}
        pbr['baseColorFactor'][:3]=colors[name]
        pbr['metallicFactor']=0.
        pbr['roughnessFactor']=.135 if name=='Tail cover' else .225
    if name in {'Head projector','Tail lens','Registration light','Dash display'}:
        emission = shader.inputs['Emission Color'].default_value[:3] if shader else color
        factor=.27 if name=='Registration light' else .10 if name=='Dash display' else .62
        entry['emissiveFactor']=list(value*factor for value in emission)
    index=len(glb.document['materials'])
    glb.document['materials'].append(entry)
    return index


def shell_regions(obj, triangles, indices):
    # The studio fascia is welded. Preserve the author's precise front/rear masks
    # while making rigid panels available to the runtime deformation system.
    center=triangles[:, :, :3].mean(axis=1)
    x=np.abs(center[:, 0])
    y=center[:, 1]+RIDE
    longitudinal=center[:, 2]
    upward=triangles[:, :, 4].mean(axis=1)
    panel_bits = {}
    for bit, name in ((1, 'Front fascia · cooling and lighting apertures'),
                      (2, 'Rear fascia · exhaust grille aperture')):
        group = obj.vertex_groups.get(name)
        if group is not None:
            panel_bits[group.index] = bit
    weights = np.zeros(len(obj.data.vertices), np.uint8)
    for vertex in obj.data.vertices:
        for member in vertex.groups:
            weights[vertex.index] |= panel_bits.get(member.group, 0)
    regions=np.full(len(triangles),'body',dtype='<U13')
    hood_edge=np.interp(longitudinal, [.8726,1.42,2.0454],[.543,.470,.397])
    hood=(longitudinal>.8726)&(longitudinal<2.0454)&(x<hood_edge)&(upward>.20)&(y>.48)
    rear_deck=(longitudinal<-.56)&(longitudinal>-2.11)&(x<.777)&(upward>.28)&(y>.53)
    regions[hood]='hood_trim'
    regions[rear_deck]='rear_deck'
    front=np.count_nonzero(weights[indices]&1,axis=1)>=2
    rear=np.count_nonzero(weights[indices]&2,axis=1)>=2
    regions[front | ((longitudinal>2.005-.30*x*x)&(y<.328))]='bumper_front'
    regions[rear | ((longitudinal<-2.035+.16*x*x)&(y<.415))]='bumper_rear'
    return regions


def simplify(chunks, ratio, preserve_panels, with_normals, dissolve=False):
    """Collapse evaluated parts as a group while pinning welded panel and aperture edges."""
    arrays=[]
    slots=[]
    for i, triangles in enumerate(chunks):
        arrays.append(triangles)
        slots.extend([i]*len(triangles))
    if not slots:
        return [[] for _ in chunks]
    source=np.concatenate(arrays)
    vertices, indices=np.unique(np.round(source[:,:,:3],6).reshape(-1,3),axis=0,return_inverse=True)
    faces=indices.reshape(-1,3)
    distinct=(faces[:,0]!=faces[:,1])&(faces[:,0]!=faces[:,2])&(faces[:,1]!=faces[:,2])
    faces=faces[distinct]
    slots=np.int32(slots)[distinct]
    result=[[] for _ in chunks]
    if len(faces)<30 or ratio>=.999:
        return chunks
    mesh=bpy.data.meshes.new('Foundry LOD source')
    obj=bpy.data.objects.new('Foundry LOD source',mesh)
    bpy.context.scene.collection.objects.link(obj)
    mesh.from_pydata(vertices.tolist(),[],faces.tolist())
    mesh.update()
    for slot in range(len(chunks)):
        mesh.materials.append(bpy.data.materials['Foundry LOD slot'])
    mesh.polygons.foreach_set('material_index',slots)
    mesh.polygons.foreach_set('use_smooth',np.ones(len(faces),np.bool_))
    modifier=obj.modifiers.new('Vehicle distance budget','DECIMATE')
    if dissolve:
        modifier.decimate_type='DISSOLVE'
        modifier.angle_limit=.013
        modifier.delimit={'MATERIAL', 'NORMAL'}
        modifier.use_dissolve_boundaries=False
    else:
        modifier.ratio=ratio
        modifier.use_collapse_triangulate=True
    if preserve_panels and not dissolve:
        edges=np.sort(np.column_stack((faces.ravel(),np.roll(faces,1,axis=1).ravel())),axis=1)
        unique,index,counts=np.unique(edges,axis=0,return_inverse=True,return_counts=True)
        order=np.argsort(index,kind='stable')
        starts=np.r_[0,np.cumsum(counts)[:-1]][counts==2]
        seam=counts!=2
        seam[counts==2]=slots[order[starts]//3]!=slots[order[starts+1]//3]
        protected=np.zeros(len(vertices),dtype=bool)
        protected[unique[seam]]=True
        group=obj.vertex_groups.new(name='Surface interior')
        group.add(np.flatnonzero(~protected).tolist(),1.,'REPLACE')
        modifier.vertex_group=group.name
        modifier.vertex_group_factor=1.
    evaluation=obj.evaluated_get(bpy.context.evaluated_depsgraph_get())
    lowered=evaluation.to_mesh()
    try:
        lowered.calc_loop_triangles()
        coords=read(lowered.vertices,'co',3)
        loops=read(lowered.loops,'vertex_index',1,np.int32).ravel()
        normals=read(lowered.corner_normals,'vector',3)
        corners=np.float32(np.column_stack((coords[loops],normals,np.zeros((len(loops),2)))))
        triangles=read(lowered.loop_triangles,'loops',3,np.int32)
        assignments=read(lowered.loop_triangles,'material_index',1,np.int32).ravel()
        for index,original in enumerate(chunks):
            series=corners[triangles[assignments==index]]
            if len(series) and with_normals and len(original):
                original=original.reshape(-1,8)
                lookup=cKDTree(original[:,:3])
                _, nearest=lookup.query(series[:,:,:3].reshape(-1,3),k=1,workers=1)
                estimate=original[nearest,3:6].reshape(-1,3,3)
                agreement=np.einsum('ijk,ijk->ij',estimate,series[:,:,3:6])>.38
                series[:,:,3:6]=np.where(agreement[:,:,None],estimate,series[:,:,3:6])
            result[index]=series
    finally:
        evaluation.to_mesh_clear()
        bpy.data.objects.remove(obj,do_unlink=True)
        bpy.data.meshes.remove(mesh)
    return result


def sample_tree(triangles):
    points,index=np.unique(triangles[:,:,:3].reshape(-1,3),axis=0,return_inverse=True)
    return BVHTree.FromPolygons(points.tolist(),index.reshape(-1,3).tolist(),all_triangles=True)


def shutline_curve(obj):
    spline=obj.data.splines[0]
    points=[coordinate(obj.matrix_world @ point.co.to_3d()) for point in spline.points]
    door='door shut line' in obj.name
    guide=Vector((-1. if obj.name.startswith('Left') else 1.,0.,0.) if door else (0.,1.,0.))
    return 'body' if door else 'hood_trim',points,guide,obj.data.bevel_depth


def shutline_ribbon(tree,points,guide,width):
    # A thin tube above a production surface can intersect a decimated face
    # repeatedly. Project the whole strip onto the final surface of each LOD.
    track=[points[0]]
    for a,b in zip(points,points[1:]):
        steps=max(1,int((b-a).length/.006)+1)
        track.extend(a.lerp(b,step/steps) for step in range(1,steps+1))
    rows=[]
    for index,center in enumerate(track):
        tangent=(track[min(index+1,len(track)-1)]-track[max(0,index-1)]).normalized()
        width_axis=guide.cross(tangent).normalized()*width
        pair=[]
        for side in (-1.,1.):
            point=center+width_axis*side
            hit,normal,_,_=tree.ray_cast(point+guide*.035,-guide,.085)
            if hit is None:
                break
            if normal.dot(guide)<0:
                normal=-normal
            pair.append((*tuple(hit+guide*.0035),*tuple(normal),0.,0.))
        rows.append(pair)
    triangles=[]
    for a,b in zip(rows,rows[1:]):
        if len(a)!=2 or len(b)!=2:
            continue
        for triangle in ((a[0],a[1],b[1]),(a[0],b[1],b[0])):
            p,q,r=(Vector(v[:3]) for v in triangle)
            triangles.append(triangle if (q-p).cross(r-p).dot(guide)>0 else triangle[::-1])
    return np.float32(triangles)


def patch_on_lamp(tree, x, height, width, tall, facing, depth):
    coords=[]
    columns=8
    for up in (-.5,.5):
        for t in np.linspace(-.5,.5,columns):
            hit,n,_,_=tree.ray_cast((x+t*width,height+tall*up,facing*3.),(0,0,-facing))
            if hit is None:
                raise ValueError(f'Foundry lamp surface missing at x={x+t*width:.4f}, h={height+tall*up:.4f}')
            if n.z*facing<0.:
                n=-n
            coords.append((hit+n*depth,n))
    rows=np.zeros((len(coords),8),np.float32)
    rows[:,:6]=[(*p,*n) for p,n in coords]
    faces=[]
    for i in range(columns-1):
        for tri in ((i,i+1,i+columns+1),(i,i+columns+1,i+columns)):
            a,b,c=rows[list(tri),:3]
            faces.append(tri if np.cross(b-a,c-a)[2]*facing>0 else tri[::-1])
    return rows[np.asarray(faces)]


def mount(tree,x,height,facing,width,span):
    point,raw_normal,_,_=tree.ray_cast((x,height,facing*3.),(0,0,-facing))
    if point is None:
        raise ValueError(f'Cannot fit Foundry optic at x={x}, h={height}')
    normal=raw_normal*(1 if raw_normal.z*facing>0 else -1)
    if normal.z*facing<.22:
        normal=Vector((normal.x,normal.y,.31*facing)).normalized()
    right=Vector((0.,1.,0.)).cross(normal).normalized()*width
    up=normal.cross(right).normalized()*span
    placed=point+normal*.003
    matrix=Matrix(([*right,0.],[*up,0.],[*normal,0.],[*placed,1.]))
    return [value for row in matrix for value in row]


def fit_optics(buckets, material_id):
    additions={}
    locators={}
    for side,sign in SIDE_SUFFIX.items():
        letter=-1. if sign=='neg' else 1.
        front=np.concatenate(buckets['glazing','headlamp_'+sign,'Head cover'])
        rear=np.concatenate(buckets['optics','taillamp_'+sign,'Optical liner'])
        front_tree=sample_tree(front)
        rear_tree=sample_tree(rear)
        # A molded cover follows the outline of the rear lamp housing. Locate
        # light emission at the cover exterior with the projectors underneath.
        cover=rear.copy()
        cover[:,:,2]-=.009
        tail_tree=sample_tree(cover)
        additions['taillamp_'+sign,'Tail cover']=cover
        head_x, head_z = ((.651, .409) if front_tree.ray_cast(
            (letter*.651, .409-RIDE, 3.), (0, 0, -1.))[0] is not None else (.58, .407))
        locators['head',sign]=mount(front_tree,letter*head_x,head_z-RIDE,1.,.112,.024)
        locators['tail',sign]=mount(tail_tree,letter*.452,.480-RIDE,-1.,.121,.029)
        for kind,tree,group,material,x,z,width,height,facing,depth in (
                ('front_signal',front_tree,'signal_front_','Indicator lens',.742,.467,.076,.010,1.,-.006),
                ('rear_signal',rear_tree,'signal_rear_','Indicator lens',.537,.4489,.075,.010,-1.,.0058),
                ('reverse',rear_tree,'taillamp_','Reverse lens',.2647,.4521,.073,.010,-1.,.0058)):
            if kind == 'front_signal':
                placements = ((x, z, width), (.736, .461, .058), (.707, .438, .051),
                              (.620, .464, .095))
                for x, z, width in placements:
                    try:
                        patch = patch_on_lamp(tree, letter*x, z-RIDE, width, height, facing, depth)
                        break
                    except ValueError:
                        continue
                else:
                    raise ValueError(f'No valid indicator mounting patch for Foundry {side} headlamp')
            else:
                patch = patch_on_lamp(tree, letter*x, z-RIDE, width, height, facing, depth)
            additions[group+sign,material] = patch
            locators[kind,sign] = mount(front_tree if facing>0 else tail_tree,
                                       letter*x,z-RIDE,facing,width*.48,height*.53)
        for material in ('Indicator lens','Reverse lens','Tail cover'):
            material_id(material,None)
    return additions,locators


def export(path):
    collection=bpy.data.collections['FOUNDRY GT']
    assert float(collection.objects['Foundry GT · move entire vehicle']['Wheelbase (m)'])==2.67
    # Export the outer skin and stamped screen without an invisible second
    # solidified layer. The authored wheel liners and damage backing are separate.
    for obj in collection.all_objects:
        if obj.name==SHELL or 'stamped mesh screen' in obj.name or any(
                slot.material and slot.material.name.startswith('12 · ') for slot in obj.material_slots):
            for modifier in obj.modifiers:
                if modifier.type=='SOLIDIFY':
                    modifier.show_viewport=False
    bpy.context.view_layer.update()
    deps=bpy.context.evaluated_depsgraph_get()
    glb=Glb()
    glb.document['asset'].update(generator='Apex Relay Foundry GT authoring export',
                                 extras={'source':'Foundry GT Endurance · authored Blender model', 'rideMetres':RIDE})
    glb.document['extensionsUsed']=['KHR_materials_clearcoat','KHR_materials_ior','KHR_materials_transmission']
    ids={}

    def material_id(name,source):
        if name not in ids:
            ids[name]=register(glb,name,source)
        return ids[name]

    buckets=defaultdict(list)
    shutlines=[]
    seen = set()
    for layer in sorted(collection.children,key=lambda c:c.name):
        if layer.hide_render or layer.name.startswith('Hidden tooling'):
            continue
        division = layer.name[:2]
        for obj in sorted(layer.all_objects,key=lambda o:o.name):
            if obj in seen or obj.type not in {'MESH','CURVE','FONT'} or obj.hide_render:
                continue
            seen.add(obj)
            if obj.type=='CURVE' and any(mark in obj.name for mark in ('shutline','door shut line')):
                shutlines.append(shutline_curve(obj))
                continue
            triangles,slots,vertices=object_triangles(obj,deps)
            if not len(triangles):
                continue
            if division == '05':
                position_cockpit_control(obj.name, triangles)
            regions=shell_regions(obj,triangles,vertices) if obj.name==SHELL else None
            for slot in np.unique(slots):
                selected=slots==slot
                source=obj.material_slots[int(slot)].material if len(obj.material_slots)>slot else None
                group,finish,budget=classified(obj,source.name if source else '',division)
                material_id(finish,source)
                faces=triangles[selected]
                if regions is not None:
                    for region in np.unique(regions[selected]):
                        buckets['shell',str(region),finish].append(faces[regions[selected]==region])
                    continue
                if finish in {'Window','Head cover'} or 'rear lamp housing' in obj.name:
                    guide={ 'windshield':(0.,.70, .70), 'window_rear':(0.,.70,-.70),
                        'window_side_neg':(-1.,0.,0.), 'window_side_pos':(1.,0.,0.),
                        'headlamp_neg':(0.,.30,1.), 'headlamp_pos':(0.,.30,1.),
                        'taillamp_pos':(0.,0.,-1.), 'taillamp_neg':(0.,0.,-1.)}[group]
                    faces=faces[oncoming_surface(faces,guide)]
                if len(faces):
                    buckets[budget,group,finish].append(faces)

    lamps,locators=fit_optics(buckets,material_id)
    pivots={'steering':steering_pivot()}
    for axle,station in enumerate((-1.375,1.295)):
        for side in range(2):
            name=f'{"Left" if side==0 else "Right"} {"front" if axle==0 else "rear"} · rolling assembly'
            pivot=coordinate(bpy.data.objects[name].matrix_world.translation)
            assert abs(float(pivot.z)-(STATION-station))<.00002
            for family in ('wheel','brake'):
                pivots[f'{family}{axle*2+side}']=list(pivot)

    shell_keys=sorted(key for key in buckets if key[0]=='shell')
    shell_data=[np.concatenate(buckets.pop(key)) for key in shell_keys]
    assets={key:np.concatenate(arrays) for key,arrays in buckets.items()}
    print(f'Foundry import: {sum(len(v) for v in shell_data)+sum(len(v) for v in assets.values()):,} source triangles',flush=True)
    bpy.data.materials.new('Foundry LOD slot')
    partitions = shell_data
    for level in range(3):
        prepared = {}
        # Lower LODs start from the preceding welded mesh instead of rebuilding
        # the full authoring tessellation and its protected boundaries each time.
        previous_shell_ratio = LOD['shell'][level-1] if level else 1.
        partitions = simplify(partitions, LOD['shell'][level] / previous_shell_ratio, level == 0, True)
        visible_shell = simplify(shell_data, 0., False, True, dissolve=True) if level == 0 else partitions
        for (_,group,finish),faces in zip(shell_keys,visible_shell):
            if len(faces):
                prepared.setdefault((group,finish),[]).append(faces)
        if level<2:
            tree=sample_tree(np.concatenate([faces for faces in visible_shell if len(faces)]))
            seam_material='Coachwork seam'
            material_id(seam_material,None)
            for group,points,guide,width in shutlines:
                ribbon=shutline_ribbon(tree,points,guide,width*(1.02 if not level else 1.26))
                if len(ribbon):
                    prepared.setdefault((group,seam_material),[]).append(ribbon)
        for key, faces in sorted(assets.items()):
            budget, group, finish = key
            ratio = LOD[budget][level]
            if not ratio:
                continue
            previous_ratio = LOD[budget][level-1] if level else 1.
            reduced = simplify([faces], ratio / previous_ratio, False,
                               budget in {'surface','glazing','optics','duct','screen'})[0]
            if len(reduced):
                assets[key] = reduced
                prepared.setdefault((group,finish),[]).append(reduced)
        for key,faces in lamps.items():
            prepared.setdefault(key,[]).append(faces)
        parts=[]
        for (group,finish),faces in prepared.items():
            triangles=np.concatenate(faces)
            planar_uv(triangles)
            pivot=pivots.get(group)
            if pivot is not None:
                if finish=='Tire':
                    apply_tread_uv(triangles,np.float32(pivot))
                triangles[:,:,:3]-=np.float32(pivot)
            parts.append(Part(group,ids[finish],triangles,pivot))
        groups={p.group for p in parts}
        assert {'body','hood_trim','rear_deck','bumper_front','bumper_rear','cabin','engine_bay','steering',
                'headlamp_neg','headlamp_pos','taillamp_neg','taillamp_pos','windshield',
                *(f'{name}{i}' for name in ('wheel','brake') for i in range(4))} <= groups,groups
        first=len(glb.document['meshes'])
        count=save_parts(glb,level,parts)
        draws=sum(len(mesh['primitives']) for mesh in glb.document['meshes'][first:])
        print(f'Foundry LOD{level}: {count:,} triangles, {len(groups)} groups, {draws} draw batches',flush=True)
        for (kind,side),matrix in sorted(locators.items()):
            glb.document['scenes'][0]['nodes'].append(len(glb.document['nodes']))
            glb.document['nodes'].append({'name':f'Optics/{level}/{kind}/{side}','matrix':matrix})
    glb.save(path)
    print(f'{path.name}: {path.stat().st_size/2**20:.2f} MiB',flush=True)


if __name__=='__main__':
    export(Path(sys.argv[sys.argv.index('--')+1]).resolve())
