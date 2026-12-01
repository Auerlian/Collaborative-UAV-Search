"""Render, in Blender, how generate_world.py builds a world, step by step, from its --trace file.

Run it with Blender, not python3:

    /Applications/Blender.app/Contents/MacOS/Blender -b -P render_generation_3d.py -- trace.json \
        --fuel ~/fuel --output presentation/generation_3d.mp4

It follows the same steps as animate_generation.py, in 3D: the building is split one cut at a time, rooms get
their types, the spanning tree picks the doors and each doorway is cut, doorways are kept clear, furniture drops
in, the rooms are decorated, the drones start, the targets are placed, the three target difficulties are compared,
and the camera ends close to a hidden target. A band at the top gives each step's title and what is happening.

Models from Gazebo Fuel are read from --fuel (a copy of ~/.gz/fuel); any model it cannot find is drawn as a grey
box of its measured size. --frames 1,120,400 renders just those frames as PNGs, to check the look quickly.
--save-blend keeps the scene as a .blend file to open and adjust in Blender's window.
"""
import argparse
import json
import math
from pathlib import Path
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET

import bpy
from mathutils import Euler, Matrix, Vector

ROOT = Path(__file__).resolve().parent
FPS = 30
BACKGROUND = (0.008, 0.009, 0.012)  # the 2D video's #14161c, in linear colour
WALL_RGB = {True: (0.70, 0.70, 0.75), False: (0.92, 0.92, 0.90)}
TARGET_GLOW = (1.0, 0.12, 0.25)
DRONE_RGB = (1.0, 0.78, 0.2)
DROP_HEIGHT = 3.0  # furniture falls from this far above its place
GRAPH_HEIGHT = 2.8  # the door graph floats just above the walls


def frame(seconds):
    return 1 + round(seconds * FPS)


def srgb_to_linear(c):
    return tuple(v / 12.92 if v <= 0.04045 else ((v + 0.055) / 1.055) ** 2.4 for v in c)


# Materials, cached by colour.

MATERIALS = {}


def material(rgb, emission=0.0, roughness=0.6):
    key = (tuple(round(v, 3) for v in rgb), emission, roughness)
    if key in MATERIALS:
        return MATERIALS[key]
    mat = bpy.data.materials.new(f'rgb_{len(MATERIALS)}')
    if mat.node_tree is None:
        mat.use_nodes = True
    bsdf = next(n for n in mat.node_tree.nodes if n.type == 'BSDF_PRINCIPLED')
    colour = (*srgb_to_linear(rgb), 1.0)
    bsdf.inputs['Base Color'].default_value = colour
    bsdf.inputs['Roughness'].default_value = roughness
    if emission:
        bsdf.inputs['Emission Color'].default_value = colour
        bsdf.inputs['Emission Strength'].default_value = emission
    mat.diffuse_color = colour
    MATERIALS[key] = mat
    return mat


def boxes_object(name, boxes, collection, origin=(0.0, 0.0, 0.0)):
    """One mesh object made of boxes, each ((x, y, z) centre, (w, d, h) size, rgb), placed relative to origin."""
    verts, faces, slots, face_slots = [], [], [], []
    for (cx, cy, cz), (w, d, h), rgb in boxes:
        mat = material(rgb)
        if mat not in slots:
            slots.append(mat)
        base = len(verts)
        for dz in (-h / 2, h / 2):
            for dx, dy in ((-w / 2, -d / 2), (w / 2, -d / 2), (w / 2, d / 2), (-w / 2, d / 2)):
                verts.append((cx + dx - origin[0], cy + dy - origin[1], cz + dz - origin[2]))
        for f in ((0, 3, 2, 1), (4, 5, 6, 7), (0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7)):
            faces.append(tuple(base + i for i in f))
            face_slots.append(slots.index(mat))
    mesh = bpy.data.meshes.new(name)
    mesh.from_pydata(verts, [], faces)
    for mat in slots:
        mesh.materials.append(mat)
    for poly, slot in zip(mesh.polygons, face_slots):
        poly.material_index = slot
    obj = bpy.data.objects.new(name, mesh)
    obj.location = origin
    collection.objects.link(obj)
    return obj


# Models: each is a hidden collection, placed with collection instances.

def sdf_pose(element):
    text = element.findtext('pose') if element is not None else None
    values = [float(v) for v in text.split()] if text else []
    return (values + [0.0] * 6)[:6]


def find_fuel_model(fuel, name, version):
    """The folder of a Fuel model version in a copy of ~/.gz/fuel, or None."""
    if fuel is None or not fuel.is_dir():
        return None
    for models in fuel.glob('*/*/models'):
        for folder in models.iterdir():
            if folder.name.lower() == name.lower():
                exact = folder / str(version)
                if exact.is_dir():
                    return exact
                versions = sorted((p for p in folder.iterdir() if p.name.isdigit()), key=lambda p: int(p.name))
                if versions:
                    print(f'  {name}: version {version} not found, using {versions[-1].name}')
                    return versions[-1]
    return None


def import_file(path):
    """Import a mesh file and return the new objects.

    Blender 5 has no Collada importer, so a .dae is read from the .glb beside it, made by dae_to_glb.cpp.
    """
    if path.suffix.lower() == '.dae':
        glb = path.with_suffix('.glb')
        if not glb.is_file():
            raise ValueError(f'no {glb.name} beside it; convert the .dae files with dae_to_glb.cpp')
        path = glb
    before = set(bpy.data.objects)
    suffix = path.suffix.lower()
    if suffix == '.dae':
        bpy.ops.wm.collada_import(filepath=str(path))
    elif suffix in ('.glb', '.gltf'):
        bpy.ops.import_scene.gltf(filepath=str(path))
    elif suffix == '.obj':
        bpy.ops.wm.obj_import(filepath=str(path), forward_axis='Y', up_axis='Z')
    elif suffix == '.stl':
        bpy.ops.wm.stl_import(filepath=str(path))
    else:
        raise ValueError(f'cannot import {path.name}')
    return [o for o in bpy.data.objects if o not in before]


def make_opaque(objects):
    """Undo the zero alpha some Collada files carry over: Gazebo ignores it, Blender would draw nothing."""
    for obj in objects:
        for mat in getattr(obj.data, 'materials', None) or []:
            bsdf = next((n for n in mat.node_tree.nodes if n.type == 'BSDF_PRINCIPLED'), None) if mat.node_tree else None
            if bsdf is not None and not bsdf.inputs['Alpha'].is_linked and bsdf.inputs['Alpha'].default_value < 0.05:
                bsdf.inputs['Alpha'].default_value = 1.0
                mat.surface_render_method = 'DITHERED'


def resolve_mesh(folder, uri):
    """A mesh uri from a Fuel model.sdf (relative, model:// or a full link) as a file in that model's folder."""
    name = uri.rstrip('/').split('/')[-1]
    for candidate in [folder / uri] + list(folder.rglob(name)):
        if candidate.is_file():
            return candidate
    return None


# Colours of the Gazebo material scripts these models use.
SCRIPT_COLOURS = {'Gazebo/Wood': (0.55, 0.38, 0.22), 'Gazebo/Grey': (0.5, 0.5, 0.5), 'Gazebo/White': (0.95, 0.95, 0.95),
                  'Gazebo/Black': (0.05, 0.05, 0.05), 'Gazebo/DarkGrey': (0.25, 0.25, 0.25)}


def visual_material(visual, folder):
    """A material for an SDF visual: its PBR texture if the model has the file, else its colour."""
    texture = visual.findtext('material/pbr/metal/albedo_map')
    if texture:
        image = next(folder.rglob(texture.split('/')[-1]), None)
        if image is not None:
            key = ('texture', str(image))
            if key not in MATERIALS:
                mat = bpy.data.materials.new(image.stem)
                if mat.node_tree is None:
                    mat.use_nodes = True
                nodes, links = mat.node_tree.nodes, mat.node_tree.links
                bsdf = next(n for n in nodes if n.type == 'BSDF_PRINCIPLED')
                coords = nodes.new('ShaderNodeTexCoord')
                tex = nodes.new('ShaderNodeTexImage')
                tex.image = bpy.data.images.load(str(image))
                tex.projection = 'BOX'
                tex.projection_blend = 0.2
                links.new(coords.outputs['Object'], tex.inputs['Vector'])
                links.new(tex.outputs['Color'], bsdf.inputs['Base Color'])
                MATERIALS[key] = mat
            return MATERIALS[key]
    script = visual.findtext('material/script/name')
    if script in SCRIPT_COLOURS:
        return material(SCRIPT_COLOURS[script])
    diffuse = visual.findtext('material/diffuse')
    return material(tuple(float(v) for v in diffuse.split()[:3]) if diffuse else (0.6, 0.6, 0.6))


def primitive(visual, folder, name, collection):
    """An SDF box, cylinder or sphere visual as a Blender object at the origin, or None."""
    geometry = visual.find('geometry')
    if geometry.find('box') is not None:
        w, d, h = (float(v) for v in geometry.findtext('box/size').split())
        bpy.ops.mesh.primitive_cube_add(size=1)
        obj = bpy.context.active_object
        obj.scale = (w, d, h)
    elif geometry.find('cylinder') is not None:
        r, length = float(geometry.findtext('cylinder/radius')), float(geometry.findtext('cylinder/length'))
        bpy.ops.mesh.primitive_cylinder_add(radius=r, depth=length, vertices=24)
        obj = bpy.context.active_object
    elif geometry.find('sphere') is not None:
        bpy.ops.mesh.primitive_uv_sphere_add(radius=float(geometry.findtext('sphere/radius')))
        obj = bpy.context.active_object
    else:
        return None
    obj.name = name
    obj.data.materials.append(visual_material(visual, folder))
    for c in list(obj.users_collection):
        c.objects.unlink(obj)
    collection.objects.link(obj)
    return obj


def pose_matrix(pose):
    """An SDF pose (x, y, z, roll, pitch, yaw) as a 4x4 matrix. SDF's roll, pitch, yaw are Blender's XYZ order."""
    return Matrix.Translation(pose[:3]) @ Euler(pose[3:], 'XYZ').to_matrix().to_4x4()


def visual_root(name, matrix, scale, collection):
    root = bpy.data.objects.new(name, None)
    location, rotation, _ = matrix.decompose()
    root.location = location
    root.rotation_mode = 'QUATERNION'
    root.rotation_quaternion = rotation
    root.scale = scale
    collection.objects.link(root)
    return root


def add_visual(visual, matrix, folder, collection, name):
    """One SDF visual (a mesh, box, cylinder or sphere) at matrix in the model's frame. False if nothing was added."""
    mesh = visual.find('geometry/mesh')
    if mesh is None:
        obj = primitive(visual, folder, name, collection)
        if obj is None:
            return False  # planes and other shapes: only small labels in these models
        obj.parent = visual_root(f'{name}_pose', matrix, (1, 1, 1), collection)
        return True
    path = resolve_mesh(folder, mesh.findtext('uri', ''))
    if path is None:
        return False
    try:
        new = import_file(path)
    except Exception as error:  # a broken mesh is left out, and the model may fall back to a box
        print(f'  {name}: could not import {path.name}: {error}')
        return False
    scale = tuple(float(v) for v in (mesh.findtext('scale') or '1 1 1').split())
    root = visual_root(f'{name}_visual', matrix, scale, collection)
    make_opaque(new)
    coloured = visual.find('material') is not None
    for obj in new:
        for c in list(obj.users_collection):
            c.objects.unlink(obj)
        collection.objects.link(obj)
        if obj.parent is None:
            obj.parent = root
        # Meshes without materials of their own (STL) take the colour the SDF gives them.
        if obj.type == 'MESH' and coloured and (path.suffix.lower() == '.stl' or not obj.data.materials):
            obj.data.materials.clear()
            obj.data.materials.append(visual_material(visual, folder))
    return True


def add_sdf_visuals(sdf_path, folder, collection, prefix, links=None, model_pose=True):
    """Add the visuals of every link in an SDF model file to collection, each link placed by its pose.

    links holds the frames of links already placed, by name, for poses relative_to them; the updated dict is
    returned. model_pose applies the model's own <pose>, as Gazebo does when another model includes it.
    """
    model = ET.parse(sdf_path).getroot().find('model')
    base = pose_matrix(sdf_pose(model)) if model_pose else Matrix.Identity(4)
    links = dict(links or {})
    found = False
    for link in model.findall('link'):
        element = link.find('pose')
        relative = element.get('relative_to') if element is not None else None
        frame_ = links.get(relative, base) @ pose_matrix(sdf_pose(link))
        links[link.get('name')] = frame_
        for visual in link.findall('visual'):
            found |= add_visual(visual, frame_ @ pose_matrix(sdf_pose(visual)), folder, collection,
                                f'{prefix}_{visual.get("name")}')
    return links, found


def build_model(name, info, fuel, models_parent):
    """A collection holding the model in its own frame, as Gazebo shows it."""
    collection = bpy.data.collections.new(f'model_{name}')
    models_parent.children.link(collection)
    layer = bpy.context.view_layer.layer_collection.children[models_parent.name].children[collection.name]
    bpy.context.view_layer.active_layer_collection = layer
    found = False
    if info.get('mesh'):
        path = ROOT / info['mesh']
        if path.is_file():
            new = import_file(path)
            # Blender's glTF importer already turns Y-up into Z-up, which is what the roll does in Gazebo.
            roll = 0.0 if path.suffix.lower() in ('.glb', '.gltf') else info['roll']
            root = visual_root(f'{name}_visual', pose_matrix([0, 0, 0, roll, 0, 0]), (info['scale'],) * 3, collection)
            for obj in new:
                for c in list(obj.users_collection):
                    c.objects.unlink(obj)
                collection.objects.link(obj)
                if obj.parent is None:
                    obj.parent = root
            found = True
    elif info.get('fuel'):
        version = info['fuel'].rstrip('/').split('/')[-1]
        folder = find_fuel_model(fuel, name, version)
        if folder is not None:
            # The world places Fuel models by their origin, so their own <pose> does not apply.
            _, found = add_sdf_visuals(folder / 'model.sdf', folder, collection, name, model_pose=False)
    if not found:
        w, d, h = info['size']
        cx, cy = info['centre']
        boxes_object(f'{name}_box', [((cx, cy, info['base'] + h / 2), (w, d, h), (0.62, 0.64, 0.68))], collection)
        print(f'  {name}: no mesh found, drawn as a box')
    return collection


def place(collection, name, pose, scene_collection):
    obj = bpy.data.objects.new(name, None)
    obj.instance_type = 'COLLECTION'
    obj.instance_collection = collection
    obj.location = pose[:3]
    obj.rotation_euler = pose[3:]
    scene_collection.objects.link(obj)
    return obj


def drone_collection(models_parent, px4_models):
    """The PX4 x500 as px4_demo/drone.sdf builds it, with its lidar on a mast, from a copy of PX4's gz models.

    Without the models, a simple stand-in: body, four arms and four rotor discs, about 0.64 m across.
    """
    collection = bpy.data.collections.new('model_drone')
    models_parent.children.link(collection)
    layer = bpy.context.view_layer.layer_collection.children[models_parent.name].children[collection.name]
    bpy.context.view_layer.active_layer_collection = layer
    base = px4_models / 'x500_base' if px4_models else None
    if base is not None and (base / 'model.sdf').is_file():
        links, _ = add_sdf_visuals(base / 'model.sdf', base, collection, 'x500')
        add_sdf_visuals(ROOT / 'px4_demo' / 'drone.sdf', base, collection, 'drone', links=links, model_pose=False)
        bpy.context.view_layer.active_layer_collection = bpy.context.view_layer.layer_collection
        return collection
    print('  drone: no PX4 x500 model found (--px4-models), drawn as a simple stand-in')
    dark, rotor = (0.12, 0.13, 0.15), DRONE_RGB
    boxes = [((0, 0, 0.06), (0.22, 0.16, 0.07), dark)]
    for a in (45, 135, 225, 315):
        x, y = 0.2 * math.cos(math.radians(a)), 0.2 * math.sin(math.radians(a))
        boxes.append(((x / 2, y / 2, 0.06), (abs(x) + 0.03, abs(y) + 0.03, 0.025), dark))
        boxes.append(((x, y, 0.1), (0.26, 0.26, 0.01), rotor))
    boxes_object('drone_body', boxes, collection)
    bpy.context.view_layer.active_layer_collection = bpy.context.view_layer.layer_collection
    return collection


# Colours shared with the 2D video (animate_generation.py), as sRGB 0 to 1.

def hex_rgb(text):
    return tuple(int(text[k:k + 2], 16) / 255 for k in (1, 3, 5))


ACCENT, TREE, REJECTED, EXTRA, GREY = (hex_rgb(c) for c in ('#4fc3f7', '#81c784', '#e57373', '#ffb74d', '#8d93a3'))
TYPE_COLOURS = {kind: hex_rgb(c) for kind, c in {
    'bedroom': '#7e57c2', 'bathroom': '#26a69a', 'living_room': '#ef8a3c', 'kitchen': '#e5c13b',
    'dining_room': '#d8648a', 'cupboard': '#78909c', 'corridor': '#5c6bc0'}.items()}


def label_text(kind):
    return kind.replace('_', ' ')


def see_through(rgb, alpha, emission=0.0):
    """A see-through material, for highlights laid over the floor."""
    key = ('alpha', tuple(round(v, 3) for v in rgb), alpha, emission)
    if key not in MATERIALS:
        mat = material(rgb, emission).copy()
        bsdf = next(n for n in mat.node_tree.nodes if n.type == 'BSDF_PRINCIPLED')
        bsdf.inputs['Alpha'].default_value = alpha
        mat.surface_render_method = 'BLENDED'
        MATERIALS[key] = mat
    return MATERIALS[key]


def adopt(obj, collection):
    """Move an object made by a bpy.ops call into collection."""
    for c in list(obj.users_collection):
        c.objects.unlink(obj)
    collection.objects.link(obj)
    return obj


def rod(name, p, q, radius, mat, collection, parent=None):
    """A cylinder from point p to point q."""
    p, q = Vector(p), Vector(q)
    bpy.ops.mesh.primitive_cylinder_add(radius=radius, depth=max((q - p).length, 1e-3), vertices=12,
                                        location=(p + q) / 2)
    obj = adopt(bpy.context.active_object, collection)
    obj.name = name
    obj.rotation_euler = (q - p).to_track_quat('Z', 'Y').to_euler()
    obj.data.materials.append(mat)
    if parent is not None:  # parent is an empty with no turn or scale, so only its position needs taking off
        obj.parent = parent
        obj.location = (p + q) / 2 - Vector(parent.location)
    return obj


def empty(name, location, collection):
    obj = bpy.data.objects.new(name, None)
    obj.location = location
    collection.objects.link(obj)
    return obj


def frame_bars(name, rect, z, width, rgb, collection, emission=2.0):
    """An outline of four flat bars around rect (x0, y0, x1, y1), centred on it so it can be scaled away."""
    x0, y0, x1, y1 = rect
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
    w, h = x1 - x0, y1 - y0
    boxes = [((cx, y0 + width / 2, z), (w, width, 0.02), rgb), ((cx, y1 - width / 2, z), (w, width, 0.02), rgb),
             ((x0 + width / 2, cy, z), (width, h, 0.02), rgb), ((x1 - width / 2, cy, z), (width, h, 0.02), rgb)]
    obj = boxes_object(name, boxes, collection, origin=(cx, cy, z))
    if emission:
        obj.data.materials[0] = material(rgb, emission=emission)
    return obj


def text_plate(name, words, x, y, z, collection, size=0.5, max_width=None):
    """White words on a dark plate, lying flat for the overhead camera. Returns the plate; the words ride on it."""
    curve = bpy.data.curves.new(name, 'FONT')
    curve.body = words
    curve.align_x, curve.align_y = 'CENTER', 'CENTER'
    curve.size = size
    text = bpy.data.objects.new(name, curve)
    text.data.materials.append(material((1.0, 1.0, 1.0), emission=1.5))
    collection.objects.link(text)
    bpy.context.view_layer.update()
    if max_width and text.dimensions[0] > max_width:
        curve.size = size * max_width / text.dimensions[0]
        bpy.context.view_layer.update()
    tw, th = text.dimensions[0], text.dimensions[1]
    plate = boxes_object(f'{name}_plate', [((x, y, z), (tw + 0.35, th + 0.28, 0.02), (0.08, 0.09, 0.11))], collection,
                         origin=(x, y, z))
    text.parent = plate
    text.location = (0, 0, 0.015)
    return plate


# Animation: objects appear and disappear by scaling from nearly nothing, keyed in seconds.

def keyframe(obj, path, value, seconds, offset=0):
    """Key obj.path to value at a time in seconds, moved by offset whole frames."""
    setattr(obj, path, value)
    obj.keyframe_insert(data_path=path, frame=frame(seconds) + offset)


def full_scale(obj):
    if 'full' not in obj:
        obj['full'] = tuple(obj.scale)
    return tuple(obj['full'])


def shrunk(obj, axes):
    return tuple(0.001 if i in axes else v for i, v in enumerate(full_scale(obj)))


def show(obj, t, seconds=0.0, axes=(0, 1, 2)):
    """Grow obj to its full size from t, over seconds (at once if 0), along the given axes. Hidden before t."""
    if set(axes) != {0, 1, 2}:
        keyframe(obj, 'scale', shrunk(obj, (0, 1, 2)), t, offset=-1)  # not a sliver before it starts to grow
    keyframe(obj, 'scale', shrunk(obj, axes), t, offset=-1 if seconds == 0 else 0)
    keyframe(obj, 'scale', full_scale(obj), t + seconds)


def hide(obj, t, seconds=0.0):
    """Shrink obj away from t, over seconds (at once if 0)."""
    keyframe(obj, 'scale', full_scale(obj), t, offset=-1 if seconds == 0 else 0)
    keyframe(obj, 'scale', shrunk(obj, (0, 1, 2)), t + seconds)


def start_hidden(obj):
    keyframe(obj, 'scale', shrunk(obj, (0, 1, 2)), 0.0)


def drop_in(obj, t, seconds=0.7, height=DROP_HEIGHT):
    final = tuple(obj.location)
    show(obj, t)
    keyframe(obj, 'location', (final[0], final[1], final[2] + height), t)
    keyframe(obj, 'location', final, t + seconds)


def pulse(ring, t0, t1, period=1.2):
    for k in range(max(0, int((t1 - t0) / period))):
        s = t0 + period * k
        keyframe(ring, 'scale', (1, 1, 1), s)
        keyframe(ring, 'scale', (1.8, 1.8, 1.8), s + period / 2)
        keyframe(ring, 'scale', (1, 1, 1), s + period)


# Captions: a title, an explanation and a counter, each changing at given times.

class Captions:
    def __init__(self):
        self.changes = {'title': [], 'subtitle': [], 'counter': []}

    def set(self, t, **fields):
        for name, text in fields.items():
            self.changes[name].append((t, text))

    def segments(self, name, end):
        """(start, end, text) for each stretch of one field, merging repeats and leaving out blanks."""
        changes = sorted(self.changes[name], key=lambda c: c[0])
        out = []
        for k, (t, text) in enumerate(changes):
            until = changes[k + 1][0] if k + 1 < len(changes) else end
            if out and out[-1][2] == text and abs(out[-1][1] - t) < 1e-6:
                out[-1] = (out[-1][0], until, text)
            elif text and until > t:
                out.append((t, until, text))
        return out


# The scene.

def clear_scene():
    bpy.ops.wm.read_factory_settings(use_empty=True)


def setup_render(scene, args):
    scene.render.engine = 'BLENDER_EEVEE'
    w, h = (int(v) for v in args.size.lower().split('x'))
    scene.render.resolution_x, scene.render.resolution_y = w, h
    scene.render.resolution_percentage = 100
    scene.render.fps = FPS
    scene.eevee.taa_render_samples = args.samples
    scene.render.image_settings.file_format = 'PNG'
    scene.view_settings.view_transform = 'AgX'
    world = bpy.data.worlds.new('world')
    scene.world = world
    if world.node_tree is None:
        world.use_nodes = True
    nodes, links = world.node_tree.nodes, world.node_tree.links
    nodes.clear()
    out = nodes.new('ShaderNodeOutputWorld')
    light = nodes.new('ShaderNodeBackground')  # what lights the rooms
    light.inputs['Color'].default_value = (0.75, 0.8, 0.9, 1)
    light.inputs['Strength'].default_value = 0.9
    seen = nodes.new('ShaderNodeBackground')  # what the camera sees around the building
    seen.inputs['Color'].default_value = (*BACKGROUND, 1)
    path = nodes.new('ShaderNodeLightPath')
    mix = nodes.new('ShaderNodeMixShader')
    links.new(path.outputs['Is Camera Ray'], mix.inputs['Fac'])
    links.new(light.outputs['Background'], mix.inputs[1])
    links.new(seen.outputs['Background'], mix.inputs[2])
    links.new(mix.outputs['Shader'], out.inputs['Surface'])
    sun = bpy.data.lights.new('sun', 'SUN')
    sun.energy = 3.5
    sun.angle = math.radians(8)
    sun_obj = bpy.data.objects.new('sun', sun)
    sun_obj.rotation_euler = (math.radians(35), math.radians(15), math.radians(-30))
    scene.collection.objects.link(sun_obj)


class Reveal:
    """Builds the scene and its animation, one step after another along a running clock (self.now, in seconds)."""

    def __init__(self, trace, args):
        self.trace, self.args = trace, args
        self.events = trace['events']
        self.b = trace['building']
        self.rooms = {r['room']: r for r in trace['final']['rooms']}
        self.speed = args.speed
        self.now = 0.3
        self.captions = Captions()
        self.marks = {}  # step name -> time it starts, for the camera
        self.stills = []  # (time, name) at the end of each step, for --stills
        clear_scene()
        self.scene = bpy.context.scene
        setup_render(self.scene, args)
        self.world = bpy.data.collections.new('world')
        self.scene.collection.children.link(self.world)
        self.models_parent = bpy.data.collections.new('models')
        self.scene.collection.children.link(self.models_parent)

    def of(self, kind):
        return [e for e in self.events if e['event'] == kind]

    def secs(self, seconds):
        return seconds / self.speed

    def wait(self, seconds):
        self.now += self.secs(seconds)

    def step(self, name, title, subtitle=''):
        self.marks[name] = self.now
        self.captions.set(self.now, title=title, subtitle=subtitle, counter='')

    def say(self, subtitle):
        self.captions.set(self.now, subtitle=subtitle)

    def count(self, counter):
        self.captions.set(self.now, counter=counter)

    def done(self, name, pause):
        self.wait(pause)
        self.stills.append((self.now - 0.05, name))

    def centre(self, i):
        x, y, w, h = self.rooms[i]['rect']
        return x + w / 2, y + h / 2

    # 0. The building.

    def building(self):
        b = self.b
        self.step('building', 'Procedural world generation',
                  f'A {b["width"]:g} × {b["depth"]:g} m building, built from one random seed')
        t = b['wall_thickness']
        boxes_object('floor', [((0, 0, -0.05), (b['width'] + t, b['depth'] + t, 0.1), (0.16, 0.17, 0.2))], self.world)
        for k, e in enumerate(e for e in self.of('wall') if e['outer']):
            obj = boxes_object(e['name'], [(c, s, WALL_RGB[True]) for c, s in e['boxes']], self.world)
            show(obj, self.now + self.secs(0.2 * k), self.secs(0.6), axes=(2,))
        self.wait(1.4)
        self.done('building', 1.0)

    # 1. Splits.

    def solid_wall(self, line):
        """An inner wall without doors, with its origin at its start so it can grow along its length."""
        x0, y0, x1, y1 = line
        b = self.b
        vertical = abs(x0 - x1) < 1e-6
        length = abs(y1 - y0) if vertical else abs(x1 - x0)
        size = (b['wall_thickness'], length, b['wall_height']) if vertical else (length, b['wall_thickness'],
                                                                                  b['wall_height'])
        start = (x0, min(y0, y1), 0.0) if vertical else (min(x0, x1), y0, 0.0)
        centre = (x0, start[1] + length / 2, b['wall_height'] / 2) if vertical else (start[0] + length / 2, y0,
                                                                                      b['wall_height'] / 2)
        obj = boxes_object('solid_wall', [(centre, size, WALL_RGB[False])], self.world, origin=start)
        return obj, (1 if vertical else 0)

    def splits(self):
        splits = self.of('split')
        rooms = self.of('room')
        lines = {e['name']: e['line'] for e in self.of('wall')}
        self.walls = {}  # wall name -> the object showing it now
        self.step('splits', '1. Split the space',
                  'Binary space partitioning: cut each area in two until rooms are between 3 and 9 m')
        for n, e in enumerate(splits):
            x, y, w, h = e['rect']
            region = boxes_object(f'split_{n}_area', [((x + w / 2, y + h / 2, 0.02), (w, h, 0.02), ACCENT)],
                                  self.world, origin=(x + w / 2, y + h / 2, 0.02))
            region.data.materials[0] = see_through(ACCENT, 0.35, emission=0.6)
            self.count(f'split {n + 1} of {len(splits)}')
            self.say('A corridor: two parallel walls 2 m apart' if e['corridor'] else
                     'Too big, so it must be split' if e.get('forced') else 'Small enough, but split by chance')
            show(region, self.now, self.secs(0.25))
            for name in e['walls']:
                obj, axis = self.solid_wall(lines[name])
                show(obj, self.now + self.secs(0.15), self.secs(0.55), axes=(axis,))
                self.walls[name] = obj
            if e['corridor']:
                a, c = e['at']
                strip = (((a + c) / 2, y + h / 2, 0.015), (c - a, h, 0.01)) if e['axis'] == 'x' else \
                    ((x + w / 2, (a + c) / 2, 0.015), (w, c - a, 0.01))
                corridor = boxes_object(f'split_{n}_corridor', [(*strip, TYPE_COLOURS['corridor'])], self.world,
                                        origin=strip[0])
                show(corridor, self.now + self.secs(0.6), self.secs(0.3))
                hide(corridor, self.now + self.secs(1.0), self.secs(0.3))
            hide(region, self.now + self.secs(0.75), self.secs(0.35))
            self.wait(1.0)
        self.count(f'{len(rooms)} rooms')
        self.say(f'{len(splits)} cuts make {len(rooms)} rooms')
        self.done('splits', 1.4)

    # 2. Room types.

    def tile(self, i, kind):
        """A coloured floor tile and a label for room i as kind."""
        x, y, w, h = self.rooms[i]['rect']
        inset = 0.1
        tile = boxes_object(f'type_{i}_{kind}', [((x + w / 2, y + h / 2, 0.012), (w - 2 * inset, h - 2 * inset, 0.01),
                                                  TYPE_COLOURS[kind])], self.world, origin=(x + w / 2, y + h / 2, 0.012))
        plate = text_plate(f'label_{i}_{kind}', label_text(kind), x + w / 2, y + h / 2, self.b['wall_height'] + 0.12,
                           self.world, size=0.5, max_width=w - 0.6)
        return tile, plate

    def set_type(self, i, kind, seconds=0.45):
        old = self.room_type.get(i)
        if old:
            for obj in old:
                hide(obj, self.now, self.secs(seconds))
        self.room_type[i] = None
        if kind:
            new = self.tile(i, kind)
            for obj in new:
                show(obj, self.now, self.secs(seconds))
            self.room_type[i] = new
        self.wait(seconds)

    def types(self):
        self.room_type = {}  # room -> (tile, label) showing now
        self.step('types', '2. Give each room a type', 'Corridors and small cupboards first, then the rest by size')
        for e in [e for e in self.events if e['event'] in ('type', 'type_counts')]:
            if e['event'] == 'type_counts':
                counts = ', '.join(f'{n} {label_text(k)}' + ('s' if n > 1 else '') for k, n in e['counts'].items())
                self.say(f'The rest: {counts}. Bigger rooms are likelier living rooms, smaller ones bathrooms')
                self.wait(2.0)
                continue
            if e['why'] == 'weighted by size' and e.get('candidates'):
                top = max(e['weights']) or 1
                self.count(f'choosing a {label_text(e["kind"])}')
                self.say(f'Choosing a {label_text(e["kind"])}: the thicker the outline, the likelier the room')
                for room, weight in zip(e['candidates'], e['weights']):
                    x, y, w, h = self.rooms[room]['rect']
                    bars = frame_bars(f'candidate_{room}_{e["kind"]}', (x + 0.15, y + 0.15, x + w - 0.15, y + h - 0.15),
                                      0.03, 0.04 + 0.22 * weight / top, TYPE_COLOURS[e['kind']], self.world)
                    show(bars, self.now, self.secs(0.3))
                    hide(bars, self.now + self.secs(0.9), self.secs(0.3))
                self.wait(0.9)
                self.say(f'{label_text(e["kind"]).capitalize()}: chosen, weighted by size')
            elif e['kind'] is None:
                self.say(f'Undo: {e["why"]}')
            else:
                self.say(f'{label_text(e["kind"]).capitalize()}: {e["why"]}')
            self.set_type(e['room'], e['kind'])
            self.wait(0.15)
        self.count('')
        self.done('types', 1.4)

    # 3. Doors.

    def edge(self, name, wall, radius, rgb, emission):
        """The graph edge for a shared wall: room centre to the wall's middle to the other room's centre."""
        a, c = wall['rooms']
        mid = (wall['coord'], (wall['lo'] + wall['hi']) / 2) if wall['axis'] == 'x' else \
            ((wall['lo'] + wall['hi']) / 2, wall['coord'])
        z = GRAPH_HEIGHT
        hub = empty(name, (*mid, z), self.world)
        mat = material(rgb, emission=emission)
        for k, room in enumerate((a, c)):
            rod(f'{name}_{k}', (*self.centre(room), z), (*mid, z), radius, mat, self.world, parent=hub)
        return hub

    def wall_pieces(self, wall, centres):
        """Boxes for an inner wall with doorways at the given centres along it, as generate_world.py builds them."""
        b = self.b
        x0, y0, x1, y1 = wall['line']
        vertical = abs(x0 - x1) < 1e-6
        coord = x0 if vertical else y0
        s0, s1 = sorted((y0, y1) if vertical else (x0, x1))
        pieces, start = [], s0
        for c in sorted(centres):
            lo, hi = c - b['door_width'] / 2, c + b['door_width'] / 2
            pieces += [(start, lo, 0.0, b['wall_height']), (lo, hi, b['door_height'], b['wall_height'])]
            start = hi
        pieces.append((start, s1, 0.0, b['wall_height']))
        boxes = []
        for a, c, bottom, top in pieces:
            mid, z = (a + c) / 2, (bottom + top) / 2
            size = (b['wall_thickness'], c - a, top - bottom) if vertical else (c - a, b['wall_thickness'], top - bottom)
            boxes.append((((coord, mid, z) if vertical else (mid, coord, z)), size, WALL_RGB[False]))
        return boxes

    def cut_door(self, e, rgb):
        """Swap the door's wall for one with this doorway open, with a flash of colour in the opening."""
        walls = {w['name']: w for w in self.of('wall') if not w['outer']}
        name = next(n for n, w in walls.items() if self.wall_axis(w) == e['axis'] and
                    abs(self.wall_coord(w) - e['coord']) < 1e-6 and self.wall_span(w)[0] < e['centre'] < self.wall_span(w)[1])
        self.door_centres.setdefault(name, []).append(e['centre'])
        new = boxes_object(f'{name}_doors_{len(self.door_centres[name])}',
                           self.wall_pieces(walls[name], self.door_centres[name]), self.world)
        start_hidden(new)
        hide(self.walls[name], self.now)
        show(new, self.now)
        self.walls[name] = new
        b = self.b
        size = (0.16, b['door_width'], b['door_height']) if e['axis'] == 'x' else (b['door_width'], 0.16, b['door_height'])
        centre = (e['coord'], e['centre'], b['door_height'] / 2) if e['axis'] == 'x' else \
            (e['centre'], e['coord'], b['door_height'] / 2)
        glow = boxes_object(f'door_{e["door"]}_glow', [(centre, size, rgb)], self.world, origin=centre)
        glow.data.materials[0] = see_through(rgb, 0.6, emission=3.0)
        show(glow, self.now, self.secs(0.15))
        hide(glow, self.now + self.secs(0.35), self.secs(0.4))
        self.wait(0.35)

    @staticmethod
    def wall_axis(w):
        x0, _, x1, _ = w['line']
        return 'x' if abs(x0 - x1) < 1e-6 else 'y'

    @staticmethod
    def wall_coord(w):
        x0, y0, _, _ = w['line']
        return x0 if Reveal.wall_axis(w) == 'x' else y0

    @staticmethod
    def wall_span(w):
        x0, y0, x1, y1 = w['line']
        return sorted((y0, y1) if Reveal.wall_axis(w) == 'x' else (x0, x1))

    def doors(self):
        shared = self.of('shared_walls')[0]['walls']
        self.door_centres = {}
        self.step('doors', '3. Join the rooms with doors', 'Every pair of rooms that share enough wall could have a door')
        labels = [objs[1] for objs in self.room_type.values() if objs]
        for plate in labels:
            hide(plate, self.now, self.secs(0.5))
        nodes = []
        for i in self.rooms:
            bpy.ops.mesh.primitive_uv_sphere_add(radius=0.2, location=(*self.centre(i), GRAPH_HEIGHT))
            node = adopt(bpy.context.active_object, self.world)
            node.data.materials.append(material((1, 1, 1), emission=2.0))
            nodes.append(node)
        state = {}  # wall index -> its edge showing now
        for k, w in enumerate(shared):
            state[k] = self.edge(f'edge_{k}_grey', w, 0.035, GREY, 0.5)
        for obj in nodes + list(state.values()):
            show(obj, self.now, self.secs(0.6))
        self.wait(1.4)
        self.say('Spanning tree: take the lightest walls that join new rooms. Bedrooms weigh more, so they join last')
        self.wait(1.2)
        taken = 0

        def swap(k, rgb, radius, emission, seconds):
            new = self.edge(f'edge_{k}_{len(self.scene.objects)}', shared[k], radius, rgb, emission)
            show(new, self.now, self.secs(seconds))
            hide(state[k], self.now, self.secs(seconds))
            state[k] = new

        for e in self.of('tree_edge'):
            if e['taken']:
                taken += 1
                self.count(f'tree: {taken} doors')
                swap(e['wall'], TREE, 0.08, 2.0, 0.3)
                self.wait(0.4)
            else:
                swap(e['wall'], REJECTED, 0.03, 1.5, 0.2)
                self.wait(0.3)
        self.wait(0.6)
        for e in self.of('door'):
            if e['why'] != 'spanning tree':
                self.say(f'Then: {e["why"]}')
                swap(e['wall'], EXTRA, 0.08, 2.0, 0.35)
                self.wait(0.35)
            self.cut_door(e, TREE if e['why'] == 'spanning tree' else EXTRA)
        self.wait(0.8)
        for obj in nodes + list(state.values()):
            hide(obj, self.now, self.secs(0.6))
        for plate in labels:
            show(plate, self.now, self.secs(0.5))
        self.count(f'{len(self.of("door"))} doors')
        self.say('Every room can be reached; cupboards and bathrooms have exactly one door')
        self.done('doors', 1.6)

    # 4. Doorway clearance.

    def clearance(self):
        b = self.b
        self.step('clearance', '4. Keep doorways clear',
                  f'A {b["door_width"] + 0.2:g} × {b["door_clearance"]:g} m area on each side of every door stays '
                  'empty, so drones can fly through')
        half, depth = b['door_width'] / 2 + 0.1, b['door_clearance']
        self.zones = []
        for d in self.of('door'):
            centre = (d['coord'], d['centre'], 0.03) if d['axis'] == 'x' else (d['centre'], d['coord'], 0.03)
            size = (2 * depth, 2 * half, 0.02) if d['axis'] == 'x' else (2 * half, 2 * depth, 0.02)
            zone = boxes_object(f'zone_{d["door"]}', [(centre, size, ACCENT)], self.world, origin=centre)
            zone.data.materials[0] = see_through(ACCENT, 0.45, emission=0.8)
            show(zone, self.now, self.secs(0.6))
            self.zones.append(zone)
        self.wait(0.6)
        self.done('clearance', 1.8)

    # 5. Furniture.

    def furniture(self):
        items = self.of('furniture')
        self.step('furniture', '5. Furnish each room',
                  'Each room type has a list: required pieces, then optional ones by chance. Each piece gets 30 tries '
                  'to fit')
        for objs in self.room_type.values():
            if objs:
                hide(objs[1], self.now, self.secs(0.5))
        self.collections = {}
        print('Loading models:')
        for name, info in self.trace['models'].items():
            self.collections[name] = build_model(name, info, self.args.fuel, self.models_parent)
        bpy.context.view_layer.active_layer_collection = bpy.context.view_layer.layer_collection
        self.wait(1.5)  # the camera swings down to the rooms
        tries = 0
        for n, e in enumerate(items):
            tries += e['tries']
            self.count(f'{n + 1} pieces, {tries} tries')
            obj = place(self.collections[e['model']], e['name'], e['pose'], self.world)
            drop_in(obj, self.now, self.secs(0.7),
                    height=1.2 if e['placement'] in ('on', 'wall_hung', 'ceiling') else DROP_HEIGHT)
            self.wait(0.1)
        self.wait(0.6)
        for zone in self.zones:
            hide(zone, self.now, self.secs(0.6))
        self.say(f'{sum(not e["prop"] for e in items)} pieces of furniture and {sum(e["prop"] for e in items)} props')
        self.done('furniture', 1.6)

    # 6. Decoration.

    def decor(self):
        decor = self.of('decor')
        if not decor:
            return
        self.step('decor', '6. Decorate', 'Floor finishes, paint, rugs and posters, from a palette for each room type')
        for objs in self.room_type.values():
            if objs:
                hide(objs[0], self.now, self.secs(0.8))
        first = [e for e in decor if e['kind'] in ('floor', 'paint')]
        later = [e for e in decor if e['kind'] not in ('floor', 'paint')]
        for group, seconds in ((first, 2.0), (later, 1.4)):
            for e in group:
                boxes = [(c, s, rgb) for c, s, rgb in e['boxes']]
                middle = tuple(sum(c[i] for c, _, _ in boxes) / len(boxes) for i in range(3))
                if e['kind'] in ('floor', 'paint'):
                    middle = (middle[0], middle[1], 0.0)
                obj = boxes_object(e['name'], boxes, self.world, origin=middle)
                show(obj, self.now, self.secs(0.5), axes=(0, 1) if e['kind'] == 'floor' else
                     (2,) if e['kind'] == 'paint' else (0, 1, 2))
                self.wait(seconds / max(1, len(group)))
        self.done('decor', 1.4)

    # 7. Drones.

    def spawns(self):
        self.step('spawns', '7. Start the drones',
                  'Three drones in one open room, 1.5 m apart, each facing at least 2 m of clear flight')
        drone = drone_collection(self.models_parent, self.args.px4_models)
        for e in self.of('spawn'):
            obj = place(drone, f'drone_{e["drone"]}', [e['x'], e['y'], 0.0, 0, 0, e['yaw']], self.world)
            drop_in(obj, self.now, self.secs(0.9), height=2.0)
            # A line on the floor from the drone's edge to 2 m out: the clear flight it faces.
            arrow = boxes_object(f'drone_{e["drone"]}_heading', [((e['x'] + 1.175, e['y'], 0.02), (1.65, 0.08, 0.01),
                                                                  DRONE_RGB)], self.world, origin=(e['x'], e['y'], 0.02))
            arrow.data.materials[0] = material(DRONE_RGB, emission=3.0)
            arrow.rotation_euler = (0, 0, e['yaw'])
            show(arrow, self.now + self.secs(0.8), self.secs(0.6), axes=(0,))
            self.wait(0.45)
        self.wait(0.6)
        self.done('spawns', 1.4)

    # 8 and 9. Targets, then the three difficulties.

    def target_set(self, targets, tag):
        """Target figures with a ring each, and an outline round the furniture hiding any of them."""
        rects = {e['name']: (e['rect'], e['top']) for e in self.of('furniture')}
        out = []
        for k, e in enumerate(targets):
            obj = place(self.collections[e['model']], f'{tag}_target_{k}', e['pose'], self.world)
            bpy.ops.mesh.primitive_torus_add(major_radius=0.5, minor_radius=0.07,
                                             location=(*e['pose'][:2], e['top'] + 0.05))
            ring = adopt(bpy.context.active_object, self.world)
            ring.name = f'{tag}_target_{k}_ring'
            ring.data.materials.append(material(TARGET_GLOW, emission=6.0))
            host = None
            if e.get('on') in rects:
                rect, top = rects[e['on']]
                host = frame_bars(f'{tag}_target_{k}_host', rect, top + 0.04, 0.06, TARGET_GLOW, self.world, 4.0)
            out.append((obj, ring, host))
        return out

    def show_targets(self, found, seconds=0.6):
        for obj, ring, host in found:
            drop_in(obj, self.now, self.secs(seconds), height=1.0)
            show(ring, self.now + self.secs(0.3), self.secs(0.4))
            if host:
                show(host, self.now + self.secs(0.3), self.secs(0.4))
        self.wait(seconds + 0.2)

    def hide_targets(self, found, seconds=0.4):
        for objs in found:
            for obj in objs:
                if obj:
                    hide(obj, self.now, self.secs(seconds))
        self.wait(seconds)

    def targets(self):
        targets = self.of('target')
        difficulty = targets[0]['difficulty'] if targets else 'easy'
        self.step('targets', '8. Place the targets',
                  f'At least {self.trace["settings"]["min_targets"]}, never in the drones\' start room')
        self.wait(1.2)  # the camera rises back over the building
        found = self.target_set(targets, 'placed')
        self.count(f'{len(targets)} targets ({difficulty})')
        self.show_targets(found, 0.8)
        self.done('targets', 1.8)
        variants = self.trace.get('targets_by_difficulty', {})
        self.final_targets = found
        if len(variants) < 2:
            return
        self.hide_targets(found)
        notes = {'easy': 'Anywhere on free floor', 'medium': 'Free floor, close to furniture',
                 'hard': 'Hidden in or under furniture'}
        for level in ('easy', 'medium', 'hard'):
            if level not in variants:
                continue
            self.step(f'targets_{level}', '9. Target difficulty', f'{level.capitalize()}: {notes[level]}')
            self.count(level)
            shown = self.target_set(variants[level], level)
            self.show_targets(shown)
            self.done(f'targets_{level}', 2.2)
            if level != 'hard':
                self.hide_targets(shown)
            else:
                self.final_targets = shown

    # 10. Close-up.

    def hidden_target(self):
        variants = self.trace.get('targets_by_difficulty', {})
        pool = variants.get('hard') or self.of('target')
        return next((e for e in pool if e.get('on')), None)

    def close_up(self):
        hidden = self.hidden_target()
        if hidden is None:
            return
        host = next(e for e in self.of('furniture') if e['name'] == hidden['on'])
        how = {'lie': 'lying on its side in', 'stand': 'standing in', 'poke': 'poking out of',
               'placed': 'at a hand-placed spot in'}.get(hidden.get('hiding'), 'hidden in')
        self.step('close_up', '10. Hidden', f'On hard, targets hide in furniture: this one is {how} the '
                                             f'{host["model"].lower()}')
        for _, ring, frame_ in self.final_targets:
            hide(ring, self.now + self.secs(0.5), self.secs(0.5))
            if frame_:
                hide(frame_, self.now + self.secs(0.5), self.secs(0.5))
        self.wait(4.0)
        self.done('close_up', 3.0)

    # The camera.

    def camera(self):
        b = self.b
        cam_data = bpy.data.cameras.new('camera')
        cam_data.lens = 35
        cam_data.clip_end = 200
        cam = bpy.data.objects.new('camera', cam_data)
        self.scene.collection.objects.link(cam)
        self.scene.camera = cam
        look = bpy.data.objects.new('look', None)
        self.scene.collection.objects.link(look)
        track = cam.constraints.new('TRACK_TO')
        track.target = look
        track.track_axis = 'TRACK_NEGATIVE_Z'
        track.up_axis = 'UP_Y'
        size = max(b['width'], b['depth'] * 16 / 9)
        across = cam_data.sensor_width / 2 / cam_data.lens  # half the view's width per metre away
        down = across * 9 / 16
        # From straight above, the whole building must fit below the caption band, which covers the top 14%.
        band = 0.14
        high = max((b['width'] / 2 + 1.0) / across, (b['depth'] + 2.0) / (2 * down * (1 - band))) + 2.5
        shift = band * down * (high - 2.5)  # move the view north so the building sits below the band
        overhead, above = ((0, shift - 0.01, high), (0, shift, 0))
        angled, side = (0, -0.55 * size, 0.7 * size), (0.45 * size, -0.45 * size, 0.55 * size)
        front, centre = (0.1 * size, -0.6 * size, 0.6 * size), (0, 0, 0)
        m = self.marks
        s = self.secs
        shots = [(0.0, overhead, above), (m['furniture'], overhead, above), (m['furniture'] + s(1.8), angled, centre),
                 (m['decor'] if 'decor' in m else m['spawns'], side, centre),
                 (m['spawns'], side, centre)]
        spawns = self.of('spawn')
        if spawns:
            # Close to the drones' start room, looking down into it past its south wall.
            sx = sum(e['x'] for e in spawns) / len(spawns)
            sy = sum(e['y'] for e in spawns) / len(spawns)
            reach = max(math.hypot(e['x'] - sx, e['y'] - sy) for e in spawns) + 1.5  # all three drones in view
            # Steeply, so a drone right by a wall is not hidden behind it.
            shots += [(m['spawns'] + s(1.2), (sx + 0.2 * reach, sy - 0.55 * reach, 2.1 * reach), (sx, sy, 0.1)),
                      (m['targets'], (sx + 0.45 * reach, sy - 0.5 * reach, 2.0 * reach), (sx, sy, 0.1))]
        else:
            shots += [(m['spawns'] + s(1.0), front, centre), (m['targets'], front, centre)]
        shots.append((m['targets'] + s(1.2), overhead, above))
        hidden = self.hidden_target()
        if hidden and 'close_up' in m:
            x, y, _ = hidden['pose'][:3]
            top = hidden['top']
            rx, ry, rw, rh = self.rooms[hidden['room']]['rect']
            towards = math.atan2(ry + rh / 2 - y, rx + rw / 2 - x)
            high_up = max(top + 2.6, 3.4)
            host = next((e for e in self.of('furniture') if e['name'] == hidden['on']), None)
            back = host and self.trace['models'][host['model']]['back']
            if back:
                # The host's back is against a wall, so its open side faces into the room: look from there.
                bx, by = {'+x': (1, 0), '-x': (-1, 0), '+y': (0, 1), '-y': (0, -1)}[back]
                yaw = host['pose'][5]
                towards = math.atan2(-(bx * math.sin(yaw) + by * math.cos(yaw)),
                                     -(bx * math.cos(yaw) - by * math.sin(yaw)))
                high_up = min(top + 1.2, 2.2)
            near = 2.4 if back else 1.4
            t = m['close_up']
            shots += [(t, overhead, above),
                      (t + s(4.0), (x + near * math.cos(towards), y + near * math.sin(towards), high_up),
                       (x, y, top - 0.2)),
                      (self.now, (x + 0.85 * near * math.cos(towards + 0.35), y + 0.85 * near * math.sin(towards + 0.35),
                                  high_up - 0.3), (x, y, top - 0.2))]
        for seconds, where, at in shots:
            keyframe(cam, 'location', where, seconds)
            keyframe(look, 'location', at, seconds)

    def build(self):
        self.building()
        self.splits()
        self.types()
        self.doors()
        self.clearance()
        self.furniture()
        self.decor()
        self.spawns()
        self.targets()
        self.close_up()
        self.camera()
        self.models_parent.hide_render = True
        self.models_parent.hide_viewport = True
        self.end = self.now
        self.scene.frame_start, self.scene.frame_end = 1, frame(self.end)
        print('Steps start at frames: ' + ', '.join(f'{name} {frame(t)}' for name, t in self.marks.items()))


# Captions are drawn onto the frames by ffmpeg, so they can be changed without rendering again.

def find_font(bold):
    """A font file for the captions: DejaVu Sans as in the 2D video if matplotlib has it, otherwise Arial."""
    name = 'DejaVuSans-Bold.ttf' if bold else 'DejaVuSans.ttf'
    for root in (Path('/opt/homebrew/anaconda3/lib'), Path('/opt/homebrew/lib'), Path.home() / '.local/lib',
                 Path('/usr/lib'), Path('/Library/Frameworks/Python.framework')):
        found = next(root.glob(f'**/matplotlib/mpl-data/fonts/ttf/{name}'), None) if root.is_dir() else None
        if found:
            return found
    for path in (Path('/System/Library/Fonts/Supplemental') / ('Arial Bold.ttf' if bold else 'Arial.ttf'),
                 Path('/usr/share/fonts/truetype/dejavu') / name):
        if path.is_file():
            return path
    return None


def caption_filter(reveal, frames_dir, height):
    """An ffmpeg filter drawing a dark band at the top with the title, explanation and counter as they change."""
    bold, regular = find_font(True), find_font(False)
    if bold is None or regular is None:
        print('No font found for the captions, so the video has none.')
        return None
    k = height / 1080
    texts = frames_dir / 'captions'
    texts.mkdir(exist_ok=True)
    parts = [f'drawbox=x=0:y=0:w=iw:h={round(150 * k)}:color=0x14161c@0.8:t=fill']
    styles = {'title': (bold, 50, f'{round(96 * k)}', 30, 'white'),
              'subtitle': (regular, 27, f'{round(96 * k)}', 98, '0xc4c8d2'),
              'counter': (regular, 30, f'w-tw-{round(96 * k)}', 40, '0xc4c8d2')}
    for field, (font, size, x, y, colour) in styles.items():
        for n, (start, end, words) in enumerate(reveal.captions.segments(field, reveal.end)):
            path = texts / f'{field}_{n}.txt'
            path.write_text(words, encoding='utf-8')
            alpha = f":alpha='min(1,(t-{start:.3f})/0.35)'" if field == 'title' else ''
            parts.append(f"drawtext=fontfile='{font}':textfile='{path}':expansion=none:fontsize={round(size * k)}"
                         f":fontcolor={colour}:x={x}:y={round(y * k)}{alpha}"
                         f":enable='between(t,{start:.3f},{end - 0.001:.3f})'")
    return ','.join(parts)


def render(reveal, args):
    scene = reveal.scene
    frames_dir = args.output.with_suffix('')
    frames_dir = frames_dir.parent / f'{frames_dir.name}_frames'
    frames_dir.mkdir(parents=True, exist_ok=True)
    if args.frames and len(args.frames) > 1 and args.frames == list(range(args.frames[0], args.frames[-1] + 1)):
        scene.frame_start, scene.frame_end = args.frames[0], args.frames[-1]
        scene.render.filepath = str(frames_dir / 'frame_')
        bpy.ops.render.render(animation=True)
        return
    if args.frames:
        for f in args.frames:
            scene.frame_set(f)
            scene.render.filepath = str(frames_dir / f'frame_{f:04d}.png')
            bpy.ops.render.render(write_still=True)
            print(f'Wrote {scene.render.filepath}')
        return
    if not args.captions_only:
        scene.render.filepath = str(frames_dir / 'frame_')
        bpy.ops.render.render(animation=True)
    encode(reveal, frames_dir, args)


def encode(reveal, frames_dir, args):
    """Join the frames into the video, with the captions unless --no-captions, and save --stills."""
    ffmpeg = shutil.which('ffmpeg') or '/opt/homebrew/bin/ffmpeg'
    height = int(args.size.lower().split('x')[1])
    vf = None if args.no_captions else caption_filter(reveal, frames_dir, height)
    script = frames_dir / 'filter.txt'
    if vf:
        script.write_text(vf, encoding='utf-8')
    subprocess.run([ffmpeg, '-y', '-loglevel', 'error', '-framerate', str(FPS), '-i', str(frames_dir / 'frame_%04d.png')]
                   + (['-filter_script:v', str(script)] if vf else [])
                   + ['-c:v', 'libx264', '-pix_fmt', 'yuv420p', '-crf', '18', str(args.output)], check=True)
    print(f'Wrote {args.output} ({reveal.end:.0f} s). The frames are in {frames_dir}.')
    if args.stills:
        args.stills.mkdir(parents=True, exist_ok=True)
        for n, (t, name) in enumerate(reveal.stills):
            subprocess.run([ffmpeg, '-y', '-loglevel', 'error', '-ss', f'{t:.3f}', '-i', str(args.output),
                            '-frames:v', '1', str(args.stills / f'{n:02d}_{name}.png')], check=True)
        print(f'Saved {len(reveal.stills)} stills in {args.stills}.')


def frame_list(text):
    """'151,451,892-900' as a list of frame numbers."""
    frames = []
    for part in filter(None, text.split(',')):
        a, _, b = part.partition('-')
        frames += list(range(int(a), int(b or a) + 1))
    return frames


def main():
    argv = sys.argv[sys.argv.index('--') + 1:] if '--' in sys.argv else []
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('trace', type=Path, help='JSON file from generate_world.py --trace')
    parser.add_argument('--fuel', type=Path, help='copy of ~/.gz/fuel holding the Fuel models')
    parser.add_argument('--px4-models', type=Path,
                        help="copy of PX4-Autopilot/Tools/simulation/gz/models (x500 and x500_base), for the drones")
    parser.add_argument('--output', type=Path, default=Path('generation_3d.mp4'))
    parser.add_argument('--size', default='1920x1080', help='WIDTHxHEIGHT in pixels')
    parser.add_argument('--samples', type=int, default=32, help='Eevee samples per pixel; 8 is fine for checking')
    parser.add_argument('--speed', type=float, default=1.0, help='play faster (2) or slower (0.5)')
    parser.add_argument('--frames', type=frame_list,
                        help='render only these frames as PNGs, such as 151,451 or a range, 892-1486')
    parser.add_argument('--stills', type=Path, help='also save a PNG at the end of each step into this folder')
    parser.add_argument('--save-blend', type=Path, help='also save the scene as this .blend file')
    parser.add_argument('--no-captions', action='store_true', help='leave out the titles and explanations')
    parser.add_argument('--captions-only', action='store_true',
                        help='reuse the frames already rendered for --output and only redo the captions')
    args = parser.parse_args(argv)
    args.output = args.output.resolve()
    if args.fuel:
        args.fuel = args.fuel.expanduser().resolve()
    if args.px4_models:
        args.px4_models = args.px4_models.expanduser().resolve()
    if args.stills:
        args.stills = args.stills.resolve()
    reveal = Reveal(json.loads(args.trace.read_text()), args)
    reveal.build()
    if args.save_blend:
        bpy.ops.wm.save_as_mainfile(filepath=str(args.save_blend.resolve()))
    render(reveal, args)


if __name__ == '__main__':
    main()
