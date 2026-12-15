"""Prepare the self-contained Blender scene after the game export."""

import bpy
from mathutils import Vector


def collection(scene, name):
    result = bpy.data.collections.new(name)
    scene.collection.children.link(result)
    return result


def organize(scene):
    partitions = {}
    for obj in list(scene.objects):
        group = obj.get('relay_group', '')
        if obj.get('relay_optic'):
            name = 'Lamp mounts'
            obj.empty_display_size = .023
        elif group.startswith(('wheel', 'brake')):
            name = 'Wheels and brakes'
        elif group.startswith(('cabin', 'steering', 'tachometer', 'speedometer')):
            name = 'Interior'
        elif group.startswith(('headlamp', 'taillamp', 'signal')):
            name = 'Exterior lamps'
        elif group in {'windshield', 'window_rear', 'window_side_neg', 'window_side_pos'}:
            name = 'Glazing'
        elif group == 'engine_bay':
            name = 'Engine bay'
        else:
            name = 'Bodywork and chassis'
        if name not in partitions:
            partitions[name] = collection(scene, name)
        for owner in list(obj.users_collection):
            owner.objects.unlink(obj)
        partitions[name].objects.link(obj)
        if obj.get('relay_optic'):
            obj.hide_set(True)


def save(path, paint, color):
    # The game tints the neutral wear atlas with the active paint finish.
    nodes = paint.node_tree.nodes
    links = paint.node_tree.links
    base = nodes.get('Principled BSDF').inputs['Base Color']
    source = base.links[0].from_socket
    tint = nodes.new('ShaderNodeMixRGB')
    tint.label = 'Factory maroon finish'
    tint.blend_type = 'MULTIPLY'
    tint.inputs[0].default_value = 1.
    tint.inputs[2].default_value = (*color, 1.)
    links.new(source, tint.inputs[1])
    links.new(tint.outputs[0], base)

    scene = bpy.context.scene
    organize(scene)
    studio = collection(scene, 'Studio')
    camera = bpy.data.objects.new('Front three-quarter camera', bpy.data.cameras.new('Studio camera'))
    studio.objects.link(camera)
    camera.location = (-5.85, -7.65, 3.36)
    camera.rotation_euler = (Vector((0., -.10, .69))-camera.location).to_track_quat('-Z', 'Y').to_euler()
    camera.data.lens = 58
    scene.camera = camera
    for name, position, power, size, stretch in (
            ('Overhead reflector', (-2.5, -2.6, 5.3), 1450, 5., 2.8),
            ('Right fill', (4.7, -1.5, 2.7), 980, 4.4, 2.1),
            ('Rear strip', (1.3, 4.6, 3.2), 1250, 4.2, 1.7)):
        light = bpy.data.lights.new(name, 'AREA')
        light.energy = power
        light.shape = 'RECTANGLE'
        light.size = size
        light.size_y = stretch
        source = bpy.data.objects.new(name, light)
        studio.objects.link(source)
        source.location = position
        source.rotation_euler = (Vector((0., 0., .6))-source.location).to_track_quat('-Z', 'Y').to_euler()

    world = bpy.data.worlds.new('Studio ambient')
    scene.world = world
    world.use_nodes = True
    world.node_tree.nodes['Background'].inputs['Color'].default_value = (.20, .22, .25, 1.)
    world.node_tree.nodes['Background'].inputs['Strength'].default_value = .43
    scene.render.engine = 'CYCLES'
    scene.cycles.samples = 64
    scene.cycles.use_denoising = False
    scene.render.resolution_x = 1600
    scene.render.resolution_y = 1000
    scene.render.resolution_percentage = 100
    scene.view_settings.view_transform = 'AgX'
    for screen in bpy.data.screens:
        for area in screen.areas:
            if area.type == 'VIEW_3D':
                viewport = area.spaces.active
                viewport.clip_end = 100.
                viewport.overlay.show_overlays = False
                viewport.shading.color_type = 'MATERIAL'
                viewport.region_3d.view_distance = 6.7
                viewport.region_3d.view_location = (0., -.10, .65)
                viewport.region_3d.view_rotation = camera.rotation_euler.to_quaternion()

    bpy.ops.wm.save_as_mainfile(filepath=str(path.resolve()), compress=True)
