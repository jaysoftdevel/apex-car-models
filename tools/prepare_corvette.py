"""Make the supplied C7 Stingray self-contained and fit the driving instruments."""

from collections import defaultdict
from math import cos, pi, sin
from pathlib import Path
import sys

import bmesh
import bpy
from mathutils import Matrix, Vector
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from export_gtr import read, source_positions
from export_mustang import Cabin
from prepare_audi import image, principled


NAME = "Chevrolet Corvette C7 Stingray"
RIDE = .520
PIVOTS = {"steering":(.411,.319,.106), "tachometer":(.422,.335,.268), "speedometer":(.342,.330,.266)}
TO_BLENDER = Matrix(((1,0,0,0),(0,0,-1,0),(0,1,0,RIDE),(0,0,0,1)))
INTERIOR = {
    "Corvette dash":((.046,.050,.056),.61,.045),
    "Corvette leather":((.032,.036,.042),.60,.045),
    "Cluster graphite":((.045,.050,.058),.32,.30),
    "Cluster alloy":((.41,.45,.50),.32,.70),
    "Cluster glass":((.013,.018,.024),.24,.15),
    "Cluster markings":((.38,.49,.59),.31,.10),
    "Cluster needles":((.78,.057,.024),.27,.12),
}


def texture_node(tree, sample):
    node = tree.nodes.new("ShaderNodeTexImage")
    node.image = sample
    return node


def install_normal(material, shader, sample, strength):
    tree = material.node_tree
    tex = texture_node(tree, sample)
    normal = tree.nodes.new("ShaderNodeNormalMap")
    normal.inputs["Strength"].default_value = strength
    tree.links.new(tex.outputs["Color"], normal.inputs["Color"])
    tree.links.new(normal.outputs["Normal"], shader.inputs["Normal"])


def rebuild_maps():
    axis = np.arange(512, dtype=np.float32) / 512.
    u,v = np.meshgrid(axis,axis)
    rng = np.random.default_rng(751)
    grain = rng.normal(0.,.019,u.shape)
    ribbing = np.cos(2.*pi*(18.*u+7.*v))**18
    grooves = .078*np.cos(2.*pi*(6.*v-2.*u))**22
    relief = .70*grain + .035*ribbing - grooves
    dx = (np.roll(relief,1,1)-np.roll(relief,-1,1))*.70
    dy = (np.roll(relief,1,0)-np.roll(relief,-1,0))*.70
    normal = np.stack((dx,dy,np.ones_like(dx)),axis=-1)
    normal /= np.linalg.norm(normal,axis=-1,keepdims=True)
    rubber = np.clip(.205 + .023*ribbing - grooves*.35 + .38*grain,.14,.27)
    tire_color = image("Corvette rubber color",np.repeat(rubber[:,:,None],3,axis=-1))
    tire_normal = image("Corvette rubber normal",normal*.5+.5,data=True)
    tire = bpy.data.materials["Tire_rubber"]
    tire_shader = principled(tire,(.032,.033,.036),.79,.018)
    tire.node_tree.links.new(texture_node(tire.node_tree,tire_color).outputs["Color"],
                             tire_shader.inputs["Base Color"])
    install_normal(tire,tire_shader,tire_normal,.65)

    # Recolor the supplied crossed-flags mesh using its silhouette and a
    # planar projection. The original diffuse and metal masks are missing.
    bright = ((np.floor((u+.05*v)*15)+np.floor((v+.04*u)*9)) % 2) == 0
    checkered = np.where(bright[:,:,None],(.83,.85,.88),(.102,.115,.132))
    red = np.broadcast_to(np.array([.68,.072,.089]),checkered.shape)
    gold = (abs(u-.757)<.059) & (abs(v-.539)<.033) | (abs(u-.755)<.027) & (abs(v-.538)<.090)
    red = np.where(gold[:,:,None],(.84,.58,.20),red)
    rgb = np.where((u<.495)[:,:,None],checkered,red)
    chrome = (abs(u-.497)<.026) | (v<.05) | (v>.94) | (u<.055) | (u>.946)
    rgb = np.where(chrome[:,:,None],(.73,.77,.82),rgb)
    badge_color = image("Corvette flag colors",rgb)
    metal = np.where(chrome,.84,np.where(gold,.67,.23))
    mr = image("Corvette flag metal and roughness",
               np.stack((np.ones_like(metal),.32-.17*metal,metal),axis=-1),data=True)
    emblem = bpy.data.materials["Corvette_Logo"]
    shader = principled(emblem,(.54,.56,.58),.25,.42)
    tree = emblem.node_tree
    tree.links.new(texture_node(tree,badge_color).outputs["Color"],shader.inputs["Base Color"])
    channels = tree.nodes.new("ShaderNodeSeparateColor")
    tree.links.new(texture_node(tree,mr).outputs["Color"],channels.inputs["Color"])
    tree.links.new(channels.outputs["Green"],shader.inputs["Roughness"])
    tree.links.new(channels.outputs["Blue"],shader.inputs["Metallic"])

    for obj in bpy.context.scene.objects:
        if obj.type!="MESH" or not any(slot.material==emblem for slot in obj.material_slots):
            continue
        if obj.data.users>1:
            obj.data = obj.data.copy()
        p = source_positions(obj,obj.data)
        if obj.name=="Front_Logo":
            xy = np.column_stack((p[:,0],p[:,1]*.70+p[:,2]*.71))
        elif obj.name=="Rear_Logo":
            xy = np.column_stack((-p[:,0],p[:,2]))
        else:
            xy = np.column_stack((p[:,1]*np.sign(p[:,0].mean()),p[:,2]))
        lo,hi = xy.min(0),xy.max(0)
        uv = .02 + (xy-lo)/(hi-lo)*.96
        layer = obj.data.uv_layers.active
        if layer is None:
            layer = obj.data.uv_layers.new(name="Flag enamel")
        vertices = read(obj.data.loops,"vertex_index",1,np.int32).ravel()
        layer.data.foreach_set("uv",np.asarray(uv[vertices],dtype=np.float32).ravel())


def thin_pane(name, tint, reflected):
    material = bpy.data.materials[name]
    shader = principled(material,(.12,.15,.19),.076,.22)
    shader.inputs["Coat Weight"].default_value = .27
    tree = material.node_tree
    trans = tree.nodes.new("ShaderNodeBsdfTransparent")
    trans.inputs["Color"].default_value = (*tint,1.)
    mix = tree.nodes.new("ShaderNodeMixShader")
    mix.inputs[0].default_value = reflected
    tree.links.new(trans.outputs["BSDF"],mix.inputs[1])
    tree.links.new(shader.outputs["BSDF"],mix.inputs[2])
    tree.links.new(mix.outputs[0],tree.nodes.get("Material Output").inputs["Surface"])
    material.diffuse_color = (.35,.43,.50,.16)


def fix_headlight(name):
    obj = bpy.data.objects[name]
    if obj.data.users>1:
        obj.data = obj.data.copy()
    mesh = bmesh.new()
    mesh.from_mesh(obj.data)
    offside = [v for v in mesh.verts if (obj.matrix_world @ v.co).y > 0.]
    bmesh.ops.delete(mesh,geom=offside,context="VERTS")
    mesh.to_mesh(obj.data)
    mesh.free()
    copy = obj.copy()
    copy.name = name + " Opposite"
    copy.data = obj.data.copy()
    obj.users_collection[0].objects.link(copy)
    reflection = Matrix.Diagonal((-1.,1.,1.,1.))
    copy.data.transform(obj.matrix_world.inverted() @ reflection @ obj.matrix_world)
    copy.data.flip_normals()
    copy.data.update()


class Instruments(Cabin):
    def __init__(self, collection):
        super().__init__(defaultdict(list),2)
        self.collection = collection
        for name,(color,roughness,metallic) in INTERIOR.items():
            shader = principled(bpy.data.materials.new(name),color,roughness,metallic)
            if name in {"Cluster markings","Cluster needles"}:
                shader.inputs["Emission Color"].default_value = (*color,1.)
                shader.inputs["Emission Strength"].default_value = .69

    def collect(self,name,obj,group="cabin"):
        for modifier in list(obj.modifiers):
            bpy.ops.object.modifier_apply(modifier=modifier.name)
        obj.matrix_world = TO_BLENDER @ obj.matrix_world
        obj.data.materials.append(bpy.data.materials[name])
        self.collection.objects.link(obj)
        for collection in list(obj.users_collection):
            if collection!=self.collection:
                collection.objects.unlink(obj)
        self.groups[group].append(obj)

    def fuse(self):
        names = {"cabin":"Stingray instrument panel", "tachometer":"Stingray tachometer needle",
                 "speedometer":"Stingray speedometer needle"}
        for group,objects in self.groups.items():
            bpy.ops.object.select_all(action="DESELECT")
            for obj in objects:
                obj.select_set(True)
            bpy.context.view_layer.objects.active = objects[0]
            if len(objects)>1:
                bpy.ops.object.join()
            obj = bpy.context.view_layer.objects.active
            obj.name = names[group]
            obj["runtime_group"] = group

    def dial(self,group,radius,ticks):
        x,y,z = PIVOTS[group]
        self.cylinder("Cluster alloy",(x,y,z+.014),radius,.015)
        self.cylinder("Cluster glass",(x,y,z+.007),radius*.94,.013)
        for index in range(ticks):
            angle = pi*(-.25+1.5*index/(ticks-1))
            span = .0087 if index%4==0 else .0045
            name = "Cluster needles" if group=="tachometer" and index>ticks-5 else "Cluster markings"
            self.box(name,(x+cos(angle)*radius*.76,y+sin(angle)*radius*.76,z-.003),
                    (span,.0015,.0019),.0004,rotation=angle)
        self.box("Cluster needles",(x+radius*.31,y,z-.006),(radius*.94,.0024,.0029),.0006,group=group)
        self.cylinder("Cluster alloy",(x,y,z-.004),.0053,.0065)

    def build(self):
        self.box("Corvette dash",(.412,.342,.324),(.247,.133,.085),.036,-.052)
        self.box("Cluster graphite",(.411,.337,.289),(.222,.106,.019),.016)
        self.box("Cluster glass",(.412,.335,.278),(.212,.093,.017),.013)
        self.dial("tachometer",.048,29)
        self.dial("speedometer",.030,21)
        for line in range(3):
            self.box("Cluster markings",(.487,.344-line*.010,.264),(.019,.002,.003),.001)
        self.box("Cluster graphite",(.113,.253,.354),(.200,.105,.041),.015,-.09)
        self.box("Cluster glass",(.113,.255,.331),(.181,.086,.009),.010,-.09)
        self.box("Cluster markings",(.111,.266,.324),(.148,.003,.0019),.001)
        for index in range(4):
            self.box("Cluster markings",(.047+index*.043,.246,.323),(.020,.007,.002),.0017)
        for index in range(3):
            self.cylinder("Cluster alloy",(.052+index*.060,.186,.333),.014,.012)
            self.cylinder("Cluster graphite",(.052+index*.060,.186,.326),.011,.010)
        self.fuse()


def prepare(path):
    scene = bpy.context.scene
    original = bpy.data.objects["Corvette C7 Stingray"]
    assert original.type=="MESH" and not original.data.polygons
    original.name = "Source size guide"
    carrier = bpy.data.objects.new(NAME,None)
    scene.collection.objects.link(carrier)
    carrier.matrix_world = original.matrix_world.copy()
    for child in list(original.children):
        transform = child.matrix_world.copy()
        child.parent = carrier
        child.matrix_world = transform
    bpy.data.objects.remove(original,do_unlink=True)
    # Retain mechanical hierarchy while centering the wheels and aligning the
    # contact plane and envelope with the Stingray's production dimensions.
    geometry = Matrix.Diagonal((1.877/1.91228,2.710/2.72076,1.239/1.26118,1.))
    carrier.matrix_world = geometry @ Matrix.Translation((.014605,-.006335,.0012)) @ carrier.matrix_world
    for obj in list(bpy.data.objects):
        if obj.type in {"CAMERA","LIGHT"}:
            bpy.data.objects.remove(obj,do_unlink=True)
    bpy.context.view_layer.update()
    fix_headlight("Headlights_Housing")
    fix_headlight("Main_Lens_Reflecotr")
    bpy.context.view_layer.update()
    rebuild_maps()
    thin_pane("Glass_Windshield",(.94,.965,.985),.068)
    thin_pane("Glass_Tinted",(.74,.82,.89),.14)
    hood = bpy.data.objects["Hood.003"]
    if not hood.data.materials:
        hood.data.materials.append(bpy.data.materials["Car Paint_Black"])

    controls = bpy.data.collections.new("Driving instruments")
    scene.collection.children.link(controls)
    Instruments(controls).build()
    for obj in bpy.data.collections["Interior"].objects:
        source = "Corvette leather" if obj.name in {"Part#24","Part#26","Part#27"} else "Corvette dash"
        obj.data.materials[0] = bpy.data.materials[source]
    bpy.data.objects["Part#27"]["runtime_group"] = "steering"
    bpy.ops.object.select_all(action="DESELECT")
    scene.name = NAME
    scene.camera = None
    scene.animation_data_clear()
    scene.world = bpy.data.worlds.new("Neutral world")
    scene.world.color = (.18,.18,.18)
    if scene.node_tree:
        scene.node_tree.nodes.clear()
    scene.use_nodes = False
    scene.render.film_transparent = True
    scene.render.filepath = "//"
    scene["model"] = NAME
    scene["wheelbase_m"] = 2.710
    scene["repairs"] = "Packed replacement tire and flag maps, mirrored projector housings and working instrument mesh."
    for screen in bpy.data.screens:
        for area in screen.areas:
            if area.type == "VIEW_3D":
                space = area.spaces.active
                space.shading.type = "MATERIAL"
                space.overlay.show_overlays = False
                if space.region_3d:
                    space.region_3d.view_location = (0,0,.60)
                    space.region_3d.view_rotation = Vector((4.3,4.7,-1.62)).to_track_quat("-Z","Y")
                    space.region_3d.view_distance = 7.3
                    space.region_3d.view_perspective = "PERSP"
    for ids in (bpy.data.images,bpy.data.materials,bpy.data.meshes,bpy.data.worlds,bpy.data.cameras,bpy.data.lights,bpy.data.node_groups):
        for item in ids:
            item.use_fake_user = False
    bpy.data.orphans_purge(do_local_ids=True,do_linked_ids=True,do_recursive=True)
    assert all(obj.type in {"EMPTY","MESH"} for obj in scene.objects)
    assert all(img.packed_file for img in bpy.data.images if img.source!="VIEWER")
    bpy.context.preferences.filepaths.save_version = 0
    bpy.ops.wm.save_as_mainfile(filepath=str(path),compress=True)
    count=sum(obj.type=="MESH" for obj in scene.objects)
    packed=sum(bool(img.packed_file) for img in bpy.data.images)
    print(f"{NAME}: {count} meshes, {packed} packed texture maps and only vehicle-related objects")


if __name__=="__main__":
    prepare(Path(sys.argv[sys.argv.index("--")+1]).resolve())
