"""Isolate the 2019 TT RS, repair its tire material and fit an editable cabin."""

from collections import defaultdict
from math import cos, pi, sin
from pathlib import Path
import sys

import bpy
from mathutils import Matrix, Vector
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from export_mustang import Cabin


NAME = "2019 Audi TT RS Coupé"
RIDE = .540
WHEELBASE = 2.505
PAINT = (.016, .145, .390)
PIVOTS = {"steering": (.360, .263, .371),
          "tachometer": (.360, .423, .490), "speedometer": (.271, .411, .487)}
TO_BLENDER = Matrix(((1, 0, 0, 0), (0, 0, -1, 0),
                     (0, 1, 0, RIDE), (0, 0, 0, 1)))
CABIN_MATERIALS = {
    "Dash soft touch": ((.060, .064, .071), .67, .04),
    "Black leather": ((.029, .031, .036), .60, .02),
    "Seat Alcantara": ((.049, .053, .059), .86, .0),
    "Contrast stitching": ((.39, .027, .018), .69, .0),
    "Cabin graphite": ((.044, .049, .056), .34, .31),
    "Satin aluminum": ((.42, .48, .54), .32, .76),
    "Cabin carpet": ((.030, .032, .037), .91, .0),
    "Display face": ((.008, .016, .024), .25, .10),
    "Gauge ticks": ((.33, .40, .46), .32, .04),
    "Gauge needles": ((.78, .070, .035), .32, .04),
}


def image(name, rgb, data=False):
    height, width, _ = rgb.shape
    asset = bpy.data.images.new(name, width, height, alpha=False)
    if data:
        asset.colorspace_settings.name = "Non-Color"
    rgba = np.ones((height, width, 4), dtype=np.float32)
    rgba[:, :, :3] = rgb
    asset.pixels.foreach_set(rgba.ravel())
    asset.pack()
    asset.filepath_raw = "//textures/" + name + ".png"
    return asset


def principled(material, color, roughness, metallic):
    material.use_nodes = True
    tree = material.node_tree
    tree.nodes.clear()
    shader = tree.nodes.new("ShaderNodeBsdfPrincipled")
    shader.inputs["Base Color"].default_value = (*color, 1.)
    shader.inputs["Roughness"].default_value = roughness
    shader.inputs["Metallic"].default_value = metallic
    tree.links.new(shader.outputs["BSDF"], tree.nodes.new("ShaderNodeOutputMaterial").inputs["Surface"])
    material.diffuse_color = (*color, 1.)
    return shader


def repair_tires():
    # Pack a tile of fine rubber grain and molded relief for the source UVs.
    grid = np.arange(512, dtype=np.float32) / 512.
    u, v = np.meshgrid(grid, grid)
    rng = np.random.default_rng(809)
    grain = rng.normal(0., .012, u.shape)
    ribs = (np.cos(2. * pi * (7. * u + 2. * v)) ** 16 + np.cos(2. * pi * 9. * v) ** 22)
    relief = -.12 * ribs + .70 * grain + .038 * np.cos(2. * pi * (37. * u + 19. * v))
    dx = (np.roll(relief, 1, axis=1) - np.roll(relief, -1, axis=1)) * .78
    dy = (np.roll(relief, 1, axis=0) - np.roll(relief, -1, axis=0)) * .78
    normal = np.stack((dx, dy, np.ones_like(dx)), axis=2)
    normal /= np.linalg.norm(normal, axis=2, keepdims=True)
    # The packed color image is stored in sRGB.
    rubber = np.clip(.215 + .017 * ribs + .43 * grain, .11, .26)
    color = image("Audi rubber color", np.repeat(rubber[:, :, None], 3, axis=2))
    texture = image("Audi rubber normal", normal * .5 + .5, data=True)
    tires = bpy.data.materials["Tires"]
    shader = principled(tires, (.064, .064, .064), .81, .02)
    nodes, links = tires.node_tree.nodes, tires.node_tree.links
    albedo = nodes.new("ShaderNodeTexImage")
    albedo.image = color
    map_node = nodes.new("ShaderNodeTexImage")
    map_node.image = texture
    normal_map = nodes.new("ShaderNodeNormalMap")
    normal_map.inputs["Strength"].default_value = .58
    links.new(albedo.outputs["Color"], shader.inputs["Base Color"])
    links.new(map_node.outputs["Color"], normal_map.inputs["Color"])
    links.new(normal_map.outputs["Normal"], shader.inputs["Normal"])


def repair_glazing():
    material = bpy.data.materials["Black TInt Glass"]
    reflection = principled(material, (.12,.16,.20), .081, .25)
    reflection.inputs["Coat Weight"].default_value = .29
    tree = material.node_tree
    nodes, links = tree.nodes, tree.links
    transparent = nodes.new("ShaderNodeBsdfTransparent")
    transparent.inputs["Color"].default_value = (.92,.95,.98,1.)
    mix = nodes.new("ShaderNodeMixShader")
    grazing = nodes.new("ShaderNodeLayerWeight")
    strength = nodes.new("ShaderNodeMath")
    strength.operation = "MULTIPLY_ADD"
    strength.inputs[1].default_value = .32
    strength.inputs[2].default_value = .085
    links.new(grazing.outputs["Facing"], strength.inputs[0])
    links.new(strength.outputs[0], mix.inputs[0])
    links.new(transparent.outputs["BSDF"], mix.inputs[1])
    links.new(reflection.outputs["BSDF"], mix.inputs[2])
    links.new(mix.outputs[0], nodes.get("Material Output").inputs["Surface"])
    material.diffuse_color = (.38,.45,.52,.16)


class EditableCabin(Cabin):
    def __init__(self, collection):
        super().__init__(defaultdict(list), 2)
        self.collection = collection
        for name, (color, roughness, metal) in CABIN_MATERIALS.items():
            shader = principled(bpy.data.materials.new(name), color, roughness, metal)
            if name in {"Gauge ticks", "Gauge needles"}:
                shader.inputs["Emission Color"].default_value = (*color, 1.)
                shader.inputs["Emission Strength"].default_value = .68

    def collect(self, name, obj, group="cabin"):
        # Evaluate the bevels within the car's local axes before installing the
        # part in the original Blender coordinate system.
        for modifier in list(obj.modifiers):
            bpy.ops.object.modifier_apply(modifier=modifier.name)
        obj.matrix_world = TO_BLENDER @ obj.matrix_world
        obj.data.materials.append(bpy.data.materials[name])
        self.collection.objects.link(obj)
        for collection in list(obj.users_collection):
            if collection != self.collection:
                collection.objects.unlink(obj)
        self.groups[group].append(obj)

    def fuse(self):
        for group, objects in self.groups.items():
            bpy.ops.object.select_all(action="DESELECT")
            for obj in objects:
                obj.select_set(True)
            bpy.context.view_layer.objects.active = objects[0]
            if len(objects) > 1:
                bpy.ops.object.join()
            obj = bpy.context.view_layer.objects.active
            obj.name = "TT RS " + {"cabin":"Interior", "steering":"Steering wheel",
                                  "tachometer":"Tachometer needle", "speedometer":"Speedometer needle"}[group]
            obj["runtime_group"] = group

    def vent(self, x, y, z, radius):
        self.cylinder("Cabin graphite", (x, y, z+.012), radius, .052)
        self.cylinder("Satin aluminum", (x, y, z-.010), radius*.95, .010)
        self.cylinder("Cabin graphite", (x, y, z-.016), radius*.84, .012)
        for blade in range(8):
            angle = blade * pi / 4.
            self.box("Satin aluminum", (x+cos(angle)*radius*.48, y+sin(angle)*radius*.48, z-.024),
                     (radius*.61, radius*.067, .006), .002, rotation=angle+.35)
        self.cylinder("Dash soft touch", (x, y, z-.028), radius*.25, .015)
        self.box("Gauge ticks", (x, y, z-.037), (radius*.22, .002, .002), 0.)

    def dial(self, group, radius, count):
        x, y, z = PIVOTS[group]
        self.cylinder("Cabin graphite", (x, y, z+.011), radius, .022)
        self.cylinder("Display face", (x, y, z+.004), radius*.96, .011)
        for index in range(count):
            angle = pi * (-.25 + 1.5 * index/(count-1))
            length = .010 if index % 4 == 0 else .0045
            tick = "Gauge needles" if group == "tachometer" and index > count-5 else "Gauge ticks"
            self.box(tick, (x+cos(angle)*radius*.78, y+sin(angle)*radius*.78, z-.003),
                     (length, .0017, .003), .0005, rotation=angle)
        self.cylinder("Satin aluminum", (x, y, z-.006), .0055, .006)
        self.box("Gauge needles", (x+radius*.30, y, z-.009), (radius*.92, .0027, .0028),
                 .0007, group=group)

    def wheel(self):
        x, y, z = PIVOTS["steering"]
        bpy.ops.mesh.primitive_torus_add(major_segments=80, minor_segments=20,
                                         major_radius=.159, minor_radius=.017,
                                         location=(x,y,z))
        rim = bpy.context.object
        for vertex in rim.data.vertices:
            vertex.co.y = max(vertex.co.y, -.135 - .28 * abs(vertex.co.x))
        for polygon in rim.data.polygons:
            polygon.use_smooth = True
        self.collect("Black leather", rim, "steering")
        for side in (-1, 1):
            self.box("Cabin graphite", (x+side*.086, y+.005, z), (.139,.032,.033), .014, group="steering")
            self.box("Satin aluminum", (x+side*.106, y+.013, z-.016), (.065,.006,.003), .002, group="steering")
            self.box("Cabin graphite", (x+side*.090, y+.047, z+.037), (.026,.078,.012), .007, group="steering")
            for index in range(3):
                self.box("Gauge ticks", (x+side*.067+index*.014, y+.007, z-.019),
                         (.006,.004,.002), .001, group="steering")
        self.box("Cabin graphite", (x,y-.084,z), (.044,.102,.032), .011, group="steering")
        self.box("Satin aluminum", (x,y-.099,z-.017), (.025,.062,.007), .006, group="steering")
        self.box("Black leather", (x,y-.007,z-.016), (.132,.104,.047), .033, group="steering")
        self.box("Satin aluminum", (x,y-.007,z-.042), (.062,.008,.003), .002, group="steering")
        self.box("Contrast stitching", (x,y-.099,z-.024), (.023,.009,.003), .002, group="steering")

    def seat(self, x):
        self.box("Black leather", (x,-.161,-.206), (.463,.129,.503), .061, -.05)
        self.box("Seat Alcantara", (x,-.087,-.205), (.312,.067,.389), .032, -.085)
        self.box("Black leather", (x,.163,-.439), (.450,.571,.116), .050, -.18)
        self.box("Seat Alcantara", (x,.154,-.364), (.313,.381,.054), .026, -.17)
        self.box("Black leather", (x,.412,-.482), (.245,.183,.095), .040, -.16)
        for side in (-1, 1):
            self.box("Black leather", (x+side*.192,-.084,-.217), (.083,.098,.439), .039, -.085)
            self.box("Black leather", (x+side*.188,.155,-.391), (.087,.404,.114), .039, -.20)
            for stitch in range(12):
                self.box("Contrast stitching", (x+side*.149,.010+stitch*.027,-.325-stitch*.0047),
                         (.0032,.014,.002), .0007, -.17)
        for welt in range(5):
            self.box("Cabin graphite", (x,-.053,-.322+welt*.056), (.272,.005,.004), .0013)
        for row in range(5):
            y = .048+row*.046
            for col in range(4):
                at = x + (col-1.5)*.068
                self.box("Black leather", (at,y,-.330-row*.008), (.043,.0028,.003), .001, rotation=.53)
                self.box("Black leather", (at+.015,y-.011,-.328-row*.008), (.043,.0028,.003), .001, rotation=-.53)

    def build(self):
        self.box("Cabin carpet", (0,-.290,-.287), (1.533,.09,2.284), .034)
        self.box("Cabin graphite", (0,-.254,.748), (1.465,.392,.047), .012)
        self.box("Dash soft touch", (0,.285,.683), (1.475,.147,.38), .065, -.04)
        self.box("Dash soft touch", (0,.176,.624), (1.468,.154,.285), .045)
        self.box("Cabin graphite", (0,.244,.504), (1.357,.049,.044), .018)
        self.box("Satin aluminum", (0,.250,.478), (1.302,.008,.008), .003)
        self.box("Dash soft touch", (.352,.403,.611), (.338,.169,.205), .057)
        self.box("Display face", (.340,.418,.510), (.299,.122,.040), .019)
        self.dial("tachometer", .048, 29)
        self.dial("speedometer", .035, 21)
        self.box("Display face", (.438,.416,.485), (.030,.052,.006), .003)
        for line in range(3):
            self.box("Gauge ticks", (.437,.425-line*.011,.480), (.020,.002,.003), .0005)
        for x in (-.144,0.,.144):
            self.vent(x,.292,.471,.065)
        for x in (-.648,.646):
            self.vent(x,.304,.483,.052)
        self.box("Cabin graphite", (0,-.097,-.052), (.234,.255,1.132), .046)
        self.box("Satin aluminum", (0,.034,.201), (.185,.033,.297), .012, -.16)
        self.box("Cabin graphite", (0,.065,.222), (.113,.035,.163), .016, -.16)
        self.box("Black leather", (0,.108,.223), (.058,.102,.048), .017, -.16)
        self.box("Satin aluminum", (0,.159,.217), (.053,.024,.044), .008)
        self.cylinder("Satin aluminum", (0,.034,-.088), .037,.017, "y")
        self.cylinder("Cabin graphite", (0,.046,-.088), .028,.009, "y")
        self.box("Black leather", (0,.048,-.332), (.198,.071,.298), .027)
        self.box("Cabin carpet", (0,.254,-1.132), (1.13,.043,.402), .020)
        self.box("Cabin carpet", (0,.727,-.335), (.750,.025,.625), .011)
        for side in (-1,1):
            x = side*.360
            self.seat(x)
            self.box("Black leather", (side*.264,-.146,-.811), (.453,.123,.350), .052, -.13)
            self.box("Seat Alcantara", (side*.264,.026,-1.04), (.390,.283,.113), .037, -.27)
            self.box("Black leather", (side*.264,.206,-1.081), (.166,.115,.069), .024)
            for group, pos, size, bevel in [
                ("Dash soft touch", (side*.747,.087,-.138), (.095,.349,1.181), .039),
                ("Black leather", (side*.705,.122,-.194), (.085,.159,.705), .035),
                ("Satin aluminum", (side*.711,.252,-.032), (.024,.022,.184), .008),
                ("Cabin graphite", (side*.690,-.011,.252), (.041,.118,.139), .025),
                ("Contrast stitching", (side*.665,.149,-.194), (.003,.005,.536), .001),
            ]:
                self.box(group, pos, size, bevel)
            self.box("Cabin graphite", (side*.651,.146,-.493), (.032,.413,.023), .006, -.33)
            self.box("Contrast stitching", (side*.151,-.028,-.350), (.024,.034,.019), .006, -.18)
        for x, width in ((.312,.044),(.415,.030)):
            self.box("Satin aluminum", (x,-.211,.687), (width,.089,.015), .008, -.34)
            for strip in range(4):
                self.box("Cabin graphite", (x,-.238+strip*.016,.676-strip*.0055),
                         (width*.80,.003,.003), .001, -.34)
        self.wheel()
        self.fuse()


def isolate(path):
    scene = bpy.context.scene
    keep = {obj for name in ("Car", "Wheels", "Lights")
            for obj in bpy.data.collections[name].all_objects if obj.type == "MESH"}
    assert "Car Body" in {obj.name for obj in keep}
    for obj in list(bpy.data.objects):
        if obj not in keep:
            bpy.data.objects.remove(obj, do_unlink=True)
    for collection in list(bpy.data.collections):
        if collection.name not in {"Car", "Wheels", "Lights"} and not collection.all_objects:
            bpy.data.collections.remove(collection, do_unlink=True)
    for other in list(bpy.data.scenes):
        if other != scene:
            bpy.data.scenes.remove(other)

    # Align the road plane and use Audi's production wheelbase, width and height.
    scale = Matrix.Diagonal((1.832/1.82856, WHEELBASE/2.50067, 1.344/1.37416, 1))
    transform = scale @ Matrix.Translation((0., .00009, .00703))
    for obj in keep:
        obj.matrix_world = transform @ obj.matrix_world
        obj.hide_set(False)
        obj.select_set(False)
    bpy.context.view_layer.update()
    repair_tires()
    paint = principled(bpy.data.materials["Car Paint"], PAINT, .234, .53)
    paint.inputs["Coat Weight"].default_value = .96
    paint.inputs["Coat Roughness"].default_value = .122
    repair_glazing()

    collection = bpy.data.collections.new("Fitted interior")
    scene.collection.children.link(collection)
    EditableCabin(collection).build()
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
    scene["wheelbase_m"] = WHEELBASE
    scene["model_notes"] = "Source body and running gear with a fitted 2+2 interior and new packed rubber maps."
    for screen in bpy.data.screens:
        for area in screen.areas:
            if area.type == "VIEW_3D":
                space = area.spaces.active
                space.shading.type = "MATERIAL"
                space.overlay.show_overlays = False
                if space.region_3d:
                    space.region_3d.view_location = (0, 0, .66)
                    space.region_3d.view_rotation = Vector((4.1, 4.8, -1.60)).to_track_quat("-Z", "Y")
                    space.region_3d.view_distance = 6.8
                    space.region_3d.view_perspective = "PERSP"
    for ids in (bpy.data.images,bpy.data.materials,bpy.data.worlds,bpy.data.node_groups,
                bpy.data.meshes,bpy.data.lights,bpy.data.cameras):
        for item in ids:
            item.use_fake_user = False
    bpy.data.orphans_purge(do_local_ids=True, do_linked_ids=True, do_recursive=True)
    assert all(obj.type == "MESH" for obj in scene.objects)
    assert all(i.packed_file for i in bpy.data.images if i.source != "VIEWER")
    bpy.context.preferences.filepaths.save_version = 0
    bpy.ops.wm.save_as_mainfile(filepath=str(path), compress=True)
    packed = sum(bool(img.packed_file) for img in bpy.data.images)
    print(f"{NAME}: {len(keep)} source meshes, {len(collection.objects)} fitted assemblies, {packed} packed images")


if __name__ == "__main__":
    isolate(Path(sys.argv[sys.argv.index("--") + 1]).resolve())
