"""Common Blender authoring helpers for the Apex Relay vehicle fleet."""

from collections import defaultdict
from math import cos, pi, sin
from pathlib import Path
import bpy
import numpy as np
from mathutils import Matrix, Vector

from export_gtr import read, source_positions
from export_mustang import Cabin
from prepare_audi import image, principled


TO_BLENDER = Matrix(((1, 0, 0, 0), (0, 0, -1, 0), (0, 1, 0, 0), (0, 0, 0, 1)))
FINISHES = {
    "Paint": ((.39, .061, .016), .272, .47),
    "Coated trim": ((.024, .031, .039), .31, .45),
    "Grille": ((.027, .031, .036), .53, .28),
    "Undertray": ((.023, .027, .032), .72, .07),
    "Chrome": ((.68, .73, .79), .177, .91),
    "Mirror": ((.69, .74, .82), .095, .94),
    "Wheel spokes": ((.41, .448, .484), .307, .76),
    "Brake steel": ((.46, .48, .51), .39, .82),
    "Caliper": ((.41, .128, .024), .35, .29),
    "Tire": ((.050, .056, .064), .81, .02),
    "Window": ((.41, .48, .54), .095, .0),
    "Head lens": ((.77, .83, .91), .093, .0),
    "Head reflector": ((.67, .72, .82), .22, .58),
    "Daytime ring": ((.70, .77, .84), .242, .24),
    "Tail glass": ((.59, .023, .016), .175, .0),
    "Tail lens": ((.47, .024, .015), .26, .24),
    "Stop lens": ((.55, .018, .013), .23, .13),
    "Reverse lens": ((.64, .69, .77), .23, .18),
    "Amber reflector": ((.70, .23, .026), .28, .23),
    "Black leather": ((.056, .061, .070), .53, .03),
    "Steering rim": ((.055, .061, .068), .54, .02),
    "Seat cloth": ((.069, .076, .085), .82, .02),
    "Cabin carpet": ((.040, .046, .054), .90, .02),
    "Soft dash": ((.043, .048, .055), .61, .04),
    "Cabin graphite": ((.047, .052, .063), .46, .16),
    "Satin alloy": ((.41, .45, .49), .35, .75),
    "Contrast stitching": ((.27, .33, .38), .76, .0),
    "Display face": ((.015, .020, .025), .38, .06),
    "Gauge print": ((.68, .53, .32), .48, .02),
    "Gauge needle": ((.83, .11, .018), .38, .04),
}
GLASS = {"Window": .91, "Head lens": .88, "Tail glass": .76}
COATS = {"Paint": (.96, .149), "Coated trim": (.65, .195), "Tail lens": (.38, .23),
         "Wheel spokes": (.56, .231)}
EMISSION = {"Gauge print": .61, "Gauge needle": .68}


def rotation(z_angle):
    return Matrix.Rotation(z_angle, 4, "Z")


def mesh_points(obj, transform=None):
    if obj.type != "MESH":
        return np.array([obj.matrix_world.translation])
    graph = bpy.context.evaluated_depsgraph_get()
    evaluated = obj.evaluated_get(graph)
    mesh = evaluated.to_mesh()
    try:
        points = source_positions(evaluated, mesh)
    finally:
        evaluated.to_mesh_clear()
    if transform is not None:
        matrix = np.asarray(transform)
        points = points @ matrix[:3, :3].T + matrix[:3, 3]
    return points


def keep_objects(objects):
    keep = set(objects)
    for obj in list(bpy.data.objects):
        if obj not in keep:
            bpy.data.objects.remove(obj, do_unlink=True)
    for scene in list(bpy.data.scenes):
        if scene != bpy.context.scene:
            bpy.data.scenes.remove(scene)
    bpy.context.view_layer.update()


def map_car(objects, tire_names, wheelbase, width, height, turn=0., body_points=None):
    """Fit the imported straight-ahead pose to a centred, ground-level metre frame."""
    spin = rotation(turn)
    tires = [mesh_points(bpy.data.objects[name], spin) for name in tire_names]
    means = np.array([(points.min(0) + points.max(0))*.5 for points in tires])
    if len(means) != 4 or means[2:, 1].mean() <= means[:2, 1].mean():
        raise ValueError("Tire names must be ordered front left, front right, rear left, rear right")
    if body_points is None:
        body_points = [obj for obj in objects if obj.type == "MESH" and obj.name not in tire_names]
    body = np.concatenate([mesh_points(obj, spin) for obj in body_points])
    ground = min(points[:, 2].min() for points in tires)
    scale = Matrix.Diagonal((width / np.ptp(body[:, 0]), wheelbase / (means[2:, 1].mean()-means[:2, 1].mean()),
                             height / (body[:, 2].max()-ground), 1.))
    delta = Matrix.Translation(Vector((-means[:, 0].mean(), -means[:, 1].mean(), -ground)))
    forward = scale @ delta @ spin
    matrices = {obj: forward @ obj.matrix_world for obj in objects if obj.parent not in objects}
    for obj, matrix in matrices.items():
        obj.matrix_world = matrix
    bpy.context.view_layer.update()
    return forward


def make_finishes(overrides=None):
    palette = dict(FINISHES)
    palette.update(overrides or {})
    for name, (color, roughness, metallic) in palette.items():
        material = bpy.data.materials.get(name) or bpy.data.materials.new(name)
        shader = principled(material, color, roughness, metallic)
        if name in COATS:
            coat, polish = COATS[name]
            shader.inputs["Coat Weight"].default_value = coat
            shader.inputs["Coat Roughness"].default_value = polish
        if name in GLASS:
            material["relay_transmission"] = GLASS[name]
            if hasattr(material, "surface_render_method"):
                material.surface_render_method = "DITHERED"
            shader.inputs["IOR"].default_value = 1.5
            glass = material.node_tree.nodes.new("ShaderNodeBsdfTransparent")
            tint = (.94, .974, .99, 1.) if name != "Tail glass" else (.91, .26, .22, 1.)
            glass.inputs["Color"].default_value = tint
            mix = material.node_tree.nodes.new("ShaderNodeMixShader")
            mix.inputs[0].default_value = 1.-GLASS[name]
            links = material.node_tree.links
            links.new(glass.outputs["BSDF"], mix.inputs[1])
            links.new(shader.outputs["BSDF"], mix.inputs[2])
            links.new(mix.outputs[0], material.node_tree.nodes.get("Material Output").inputs["Surface"])
            material.diffuse_color = (*color, .18)
        if name in EMISSION:
            shader.inputs["Emission Color"].default_value = (*color, 1.)
            shader.inputs["Emission Strength"].default_value = EMISSION[name]


def assign(obj, finish, group="body"):
    if obj.data.users > 1:
        obj.data = obj.data.copy()
    obj.data.materials.clear()
    obj.data.materials.append(bpy.data.materials[finish])
    obj["relay_group"] = group
    return obj


def route_faces(obj, route):
    """Keep authored corner normals and UVs while labelling material regions."""
    mesh=obj.data
    names=[slot.material.name if slot.material else "" for slot in obj.material_slots]
    center=read(mesh.polygons,"center",3)
    m=np.asarray(obj.matrix_world)
    center=center@m[:3,:3].T+m[:3,3]
    source=read(mesh.polygons,"material_index",1,np.int32).ravel()
    indices=np.empty(len(source),dtype=np.int32)
    keys={}
    mesh.materials.clear()
    for i,(slot,point) in enumerate(zip(source,center)):
        group,finish=route(names[slot] if names and slot<len(names) else "",point)
        key=(group,finish)
        if key not in keys:
            keys[key]=len(keys)
            mesh.materials.append(bpy.data.materials[finish])
        indices[i]=keys[key]
    mesh.polygons.foreach_set("material_index",indices)
    obj["relay_slot_groups"]=",".join(group for group,finish in keys)


def trim_normals():
    """Pack distinct rough-surface details for material close-ups."""
    s = np.arange(384, dtype=np.float32)/384.
    u, v = np.meshgrid(s, s)
    rng = np.random.default_rng(3583)
    mottling = rng.normal(0., .014, u.shape)
    grooves = .078*np.cos(2.*pi*(12.*u+5.*v))**24
    weave = .029*(np.sin(2.*pi*53.*u)*np.cos(2.*pi*58.*v))
    layers = {"Tire": mottling*.4-grooves, "Black leather": mottling*.77,
              "Seat cloth": mottling*.45+weave, "Soft dash": mottling*.58}
    for name, lift in layers.items():
        materials = [bpy.data.materials[name]]
        if name == "Black leather":
            materials += [bpy.data.materials["Steering rim"]]
        dx = (np.roll(lift,1,1)-np.roll(lift,-1,1))*1.40
        dy = (np.roll(lift,1,0)-np.roll(lift,-1,0))*1.40
        normals = np.stack((dx, dy, np.ones_like(dx)), axis=2)
        normals /= np.linalg.norm(normals,axis=-1,keepdims=True)
        surface = image(name+" grain", normals*.5+.5, data=True)
        for material in materials:
            shader = next(node for node in material.node_tree.nodes if node.type == "BSDF_PRINCIPLED")
            texture = material.node_tree.nodes.new("ShaderNodeTexImage")
            texture.image = surface
            normal = material.node_tree.nodes.new("ShaderNodeNormalMap")
            normal.inputs["Strength"].default_value = .64 if name == "Tire" else .42
            material.node_tree.links.new(texture.outputs["Color"], normal.inputs["Color"])
            material.node_tree.links.new(normal.outputs["Normal"], shader.inputs["Normal"])


def mark_smooth(obj):
    for face in obj.data.polygons:
        face.use_smooth = True


def composite_collection(name):
    group = bpy.data.collections.new(name)
    bpy.context.scene.collection.children.link(group)
    return group


class Trim(Cabin):
    """Generate editable trim in game metres, then convert the parts to Blender axes."""

    def __init__(self, collection, height_offset=0.):
        super().__init__(defaultdict(list), 3)
        self.collection = collection
        self.to_blender = Matrix.Translation((0.,0.,height_offset)) @ TO_BLENDER

    def collect(self, name, obj, group="cabin"):
        obj.matrix_world = self.to_blender @ obj.matrix_world
        if self.collection not in obj.users_collection:
            self.collection.objects.link(obj)
        for collection in list(obj.users_collection):
            if collection != self.collection:
                collection.objects.unlink(obj)
        assign(obj,name,group)
        self.groups[group].append(obj)

    def fuse(self):
        for group, objects in self.groups.items():
            bpy.ops.object.select_all(action="DESELECT")
            for obj in objects:
                obj.select_set(True)
            bpy.context.view_layer.objects.active = objects[0]
            for obj in objects:
                while len(obj.modifiers):
                    bpy.context.view_layer.objects.active = obj
                    bpy.ops.object.modifier_apply(modifier=obj.modifiers[0].name)
            bpy.context.view_layer.objects.active = objects[0]
            if len(objects)>1:
                bpy.ops.object.join()
            obj = bpy.context.view_layer.objects.active
            obj.name = group.replace("_"," ").title()
            obj["relay_group"] = group
            bpy.ops.object.shade_smooth_by_angle(angle=.60)
        self.groups.clear()

    def patch(self, name, positions, group="cabin"):
        mesh = bpy.data.meshes.new(name)
        mesh.from_pydata(positions,[],[tuple(range(len(positions)))])
        obj = bpy.data.objects.new(name,mesh)
        self.collection.objects.link(obj)
        assign(obj,name,group)
        obj.matrix_world = self.to_blender
        self.groups[group].append(obj)

    def wheel(self, x, y, z, radius=.159):
        self.rim((x,y,z),radius,.018)
        for sign in (-1,1):
            self.box("Cabin graphite",(x+sign*.084,y+.007,z),(.120,.034,.037),.013,group="steering")
            self.box("Satin alloy",(x+sign*.112,y+.005,z-.018),(.057,.013,.004),.004,group="steering")
            self.box("Soft dash",(x+sign*.123,y+.020,z-.020),(.031,.022,.005),.007,group="steering")
        self.box("Satin alloy",(x,y-.091,z-.016),(.042,.077,.022),.009,group="steering")
        self.box("Black leather",(x,y,z-.018),(.134,.105,.052),.037,group="steering")
        self.cylinder_group("Satin alloy",(x,y,z-.047),.022,.003,"steering")
        self.cylinder_group("Display face",(x,y,z-.050),.015,.003,"steering")
        self.box("Gauge print",(x,y,z-.052),(.017,.003,.001),.0004,group="steering")

    def cylinder_group(self, name, position, radius, depth, group, axis="z"):
        bpy.ops.mesh.primitive_cylinder_add(vertices=40,radius=radius,depth=depth,location=position)
        obj=bpy.context.object
        if axis=="x":
            obj.rotation_euler.y=pi/2.
        if axis=="y":
            obj.rotation_euler.x=pi/2.
        self.collect(name,obj,group)

    def dial(self, pivot, radius, group=None, divisions=28):
        x,y,z=pivot
        self.cylinder("Cabin graphite",(x,y,z+.012),radius+.006,.032)
        self.cylinder("Satin alloy",(x,y,z+.001),radius,.010)
        self.cylinder("Display face",(x,y,z-.005),radius*.94,.008)
        for index in range(divisions+1):
            a=pi*(-.25+1.5*index/divisions)
            major=index%4==0
            finish="Gauge needle" if group=="tachometer" and index>=divisions-4 else "Gauge print"
            self.box(finish,(x+cos(a)*radius*.76,y+sin(a)*radius*.76,z-.010),
                     (radius*(.19 if major else .09),.0014,.0018),0.,rotation=a)
        self.cylinder("Satin alloy",(x,y,z-.013),.0046,.005)
        size=(radius*.86,.0025,.0026)
        self.box("Gauge needle",(x+radius*.31,y,z-.015),size,.0008,
                 group=group or "cabin",rotation=0. if group else .58)
        if group:
            return [x,y,z-.015]

    def seat(self, x, y, z, width=.42, height=.54):
        self.box("Black leather",(x,y,z),(width,.114,.425),.048,-.10)
        self.box("Seat cloth",(x,y+.065,z+.042),(width*.67,.049,.336),.024,-.10)
        self.box("Black leather",(x,y+.280,z-.247),(width,.512,.125),.050,-.22)
        self.box("Seat cloth",(x,y+.277,z-.168),(width*.66,.330,.050),.021,-.22)
        self.box("Black leather",(x,y+height-.043,z-.354),(width*.59,.154,.103),.041,-.23)
        for side in (-1,1):
            self.box("Black leather",(x+side*width*.414,y+.076,z+.035),(width*.21,.086,.328),.034,-.10)
            self.box("Black leather",(x+side*width*.402,y+.275,z-.186),(width*.22,.313,.088),.028,-.22)
            for k in range(13):
                self.box("Contrast stitching",(x+side*width*.32,y+.100+k*.024,z-.143-k*.0058),
                         (.0025,.011,.0022),.0006,-.22)
        for band in range(4):
            self.box("Black leather",(x,y+.354-band*.056,z-.145+band*.012),
                     (width*.59,.004,.004),.0015,-.22)

    def vent(self,x,y,z,width,height):
        self.box("Satin alloy",(x,y,z),(width,height,.026),.012)
        self.box("Display face",(x,y,z-.015),(width*.89,height*.77,.012),.009)
        for bar in range(4):
            self.box("Cabin graphite",(x,y+(bar-1.5)*height*.15,z-.023),(width*.76,.0035,.004),.001)
        self.box("Satin alloy",(x+.009,y,z-.027),(.009,height*.31,.004),.002)


def wheel_pivot(scene, corner, position):
    scene[f"relay_pivot_wheel{corner}"] = list(position)
    scene[f"relay_pivot_brake{corner}"] = list(position)


def place_wheel(objects, tire, corner, hub, radius, width):
    """Preserve the source rim and fit the wheel assembly to its physics hub."""
    point_cloud = mesh_points(tire)
    lo, hi = point_cloud.min(0), point_cloud.max(0)
    x,y,z = hub
    center = (lo+hi)*.5
    scale = Matrix.Diagonal((width/(hi[0]-lo[0]),2.*radius/(hi[1]-lo[1]),2.*radius/(hi[2]-lo[2]),1.))
    transform = Matrix.Translation((x,-z,y)) @ scale @ Matrix.Translation(-Vector(center))
    mats={obj:transform @ obj.matrix_world for obj in objects if obj.parent not in objects}
    for obj,matrix in mats.items():
        obj.matrix_world=matrix
    wheel_pivot(bpy.context.scene, corner, hub)


def save_model(name, ride, path):
    scene=bpy.context.scene
    scene.name=name
    scene["model"]=name
    scene["relay_ride"]=ride
    scene.camera=None
    scene.world=bpy.data.worlds.new("Neutral vehicle world")
    scene.world.color=(.19,.19,.19)
    scene.use_nodes=False
    scene.render.film_transparent=True
    scene.render.filepath="//"
    bpy.ops.object.select_all(action="DESELECT")
    for screen in bpy.data.screens:
        for area in screen.areas:
            if area.type=="VIEW_3D" and area.spaces.active.region_3d:
                space=area.spaces.active
                space.shading.type="MATERIAL"
                space.overlay.show_overlays=False
                space.region_3d.view_location=(0.,0.,.61)
                space.region_3d.view_rotation=Vector((4.7,5.1,-1.85)).to_track_quat("-Z","Y")
                space.region_3d.view_distance=7.6
                space.region_3d.view_perspective="PERSP"
    for ids in (bpy.data.images,bpy.data.materials,bpy.data.meshes,bpy.data.worlds,bpy.data.node_groups):
        for item in ids:
            item.use_fake_user=False
    bpy.data.orphans_purge(do_local_ids=True,do_linked_ids=True,do_recursive=True)
    for image_data in bpy.data.images:
        if image_data.source=="FILE" and not image_data.packed_file and image_data.size[0]>0:
            image_data.pack()
    bpy.context.preferences.filepaths.save_version=0
    bpy.ops.wm.save_as_mainfile(filepath=str(Path(path).resolve()),compress=True)
