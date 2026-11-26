"""Drone camera views of the search targets, for capture_dataset.py's target mode (a YOLO dataset).

Everything here is worked out from the generated world, without Gazebo: where a drone could hover, what its gimbal
camera would see, which targets are in view and how much of each is hidden, and which dataset categories a view
counts towards. capture_dataset.py renders the chosen views in Gazebo and measures the final bounding boxes from the
images (see its target mode), so the furniture boxes used here only need to be good enough to plan with.
"""
from array import array
from bisect import bisect
from dataclasses import dataclass, field
import json
import math
import random
import struct
import xml.etree.ElementTree as ET

import furniture_catalogue as fc
import generate_world as gw

# The drone camera, as in drone.sdf: 320 x 240, 1.2 rad wide, 0.2 m in front of the drone's centre.
DEFAULT_WIDTH, DEFAULT_HEIGHT = 320, 240
DEFAULT_FOV = 1.2  # radians, horizontal
DEFAULT_CLIP = (0.1, 30.0)
DEFAULT_MOUNT = (0.2, 0.0, -0.02)  # the camera's position relative to the drone's centre, in the drone's frame
DEFAULT_GIMBAL = (math.radians(0), math.radians(60))  # gimbal pitch below flat, in radians
DEFAULT_ALTITUDE = (0.8, 2.0)  # m above the floor, for the drone's centre
CEILING_GAP = 0.3  # the drone stays this far below the ceiling
DRONE_CLEARANCE = gw.DRONE_RADIUS + 0.05  # from walls and furniture

# Which way the target's face points in its own frame, as a yaw. From the mesh: the tail and the back of the head
# stick out along +x, so the face is along -x. Check against a 'front' image if the target model changes.
TARGET_FRONT_YAW = math.pi
TARGET_POINTS = 400  # points sampled over the target's surface, by area, for working out what is visible

# Tables are open underneath: only their top blocks the view. Value: the height of the underside.
OPEN_BELOW = {fc.TABLE: 0.95, fc.COFFEE_TABLE: 0.34}
# Things a detector could mistake for the target, for negative images.
LOOKALIKES = {fc.TEDDY, fc.BACKPACK, fc.PLANT, fc.SMALL_PLANT, fc.FLOOR_LAMP, fc.GUITAR, fc.TRASH_BIN, fc.VASE,
              fc.CLEANER}
LOOKALIKE_DISTANCE = 4.0  # m; a lookalike further than this is too small to count

# Dataset categories and the bins in each. Every bin of a category gets an equal share of its quota.
ANGLES = ('front', 'front_left', 'left', 'back_left', 'back', 'back_right', 'right', 'front_right')
DISTANCES = ('close', 'medium', 'far')
DEFAULT_DISTANCE_BINS = (1.5, 3.5)  # m, from the camera to the target's centre: close below, far above
DEFAULT_MAX_DISTANCE = 8.0  # m; aimed views are at most this far from their target
POSITIONS = ('centre', 'wall', 'corner', 'door', 'bed')
ROOM_TYPES = (gw.BEDROOM, gw.BATHROOM, gw.KITCHEN, gw.DINING_ROOM, gw.LIVING_ROOM, gw.CORRIDOR, gw.CUPBOARD)
NEGATIVES = ('empty', 'lookalike')
CATEGORIES = {  # name: (bins, default quota for the whole dataset)
    'angle': (ANGLES, 400),
    'distance': (DISTANCES, 400),
    'position': (POSITIONS, 300),
    'occluded': (('occluded',), 300),
    'background': (ROOM_TYPES, 250),
    'multiple': (('multiple',), 150),
    'negative': (NEGATIVES, 450),
}
NEGATIVE_SHARES = {'empty': 2 / 3, 'lookalike': 1 / 3}
DEFAULT_TOTAL = 2500
CENTRE_DISTANCE = 1.0  # m from every wall of its room
WALL_DISTANCE = 0.5  # m from a wall
CORNER_DISTANCE = 0.7  # m from two walls at right angles
DOOR_DISTANCE = 1.0  # m from the middle of a doorway
BED_DISTANCE = 0.5  # m from a bed, or hidden in one
OCCLUDED_SHARE = 0.15  # a labelled target with at least this share of its in-frame surface hidden is 'occluded'

# Planning: views tried in each world, and how they are chosen.
AIMED_VIEWS = 30  # per target
GROUP_VIEWS = 15  # per pair of targets in the same room
RANDOM_VIEWS = 40
LOOKALIKE_VIEWS = 8  # per lookalike, up to MAX_LOOKALIKES of them
MAX_LOOKALIKES = 6
VIEW_ATTEMPTS = 20  # tries to find a free spot for each view
AIM_SPREAD = 0.45  # an aimed target lands anywhere within this share of the image's half-width and half-height
MIN_SEPARATION = 0.75  # m; two views of one world are this far apart, or turned by at least MIN_TURN
MIN_TURN = math.radians(40)
OVERFLOW = 0.05  # share past a total that may be taken to fill short bins
MAX_PER_TARGET = 2  # images in which one target is labelled, per world
DEFAULT_PER_WORLD = 8
DEFAULT_MIN_BOX = 6  # px; a visible target's box must be at least this long on its longest side
EPS = 1e-9


@dataclass
class DroneCamera:
    """The camera and how the drone may carry it. pitch is the gimbal's range below flat; altitude the drone's."""
    width: int = DEFAULT_WIDTH
    height: int = DEFAULT_HEIGHT
    fov: float = DEFAULT_FOV
    near: float = DEFAULT_CLIP[0]
    far: float = DEFAULT_CLIP[1]
    mount: tuple = DEFAULT_MOUNT
    pitch: tuple = DEFAULT_GIMBAL
    altitude: tuple = DEFAULT_ALTITUDE

    @property
    def focal(self):
        """Focal length in pixels. Gazebo's pixels are square, so it is the same both ways."""
        return self.width / 2 / math.tan(self.fov / 2)

    @property
    def vertical_fov(self):
        return 2 * math.atan(self.height / 2 / self.focal)


def read_drone_camera(path, sensor_name=None):
    """Camera settings from a drone's SDF: the first camera sensor, or the one named. Returns a dict for DroneCamera.

    The sensor's own pitch is left out, since the gimbal sets it.
    """
    root = ET.parse(path).getroot()
    for link in root.iter('link'):
        for sensor in link.iter('sensor'):
            if sensor.get('type') != 'camera' or (sensor_name and sensor.get('name') != sensor_name):
                continue
            camera = sensor.find('camera')
            values = {}
            text = (sensor.findtext('pose') or '0 0 0 0 0 0').split()
            link_pose = (link.findtext('pose') or '0 0 0 0 0 0').split()
            values['mount'] = tuple(float(a) + float(b) for a, b in zip(text[:3], link_pose[:3]))
            if camera is not None:
                if camera.findtext('horizontal_fov'):
                    values['fov'] = float(camera.findtext('horizontal_fov'))
                if camera.findtext('image/width'):
                    values['width'] = int(camera.findtext('image/width'))
                if camera.findtext('image/height'):
                    values['height'] = int(camera.findtext('image/height'))
                if camera.findtext('clip/near'):
                    values['near'] = float(camera.findtext('clip/near'))
                if camera.findtext('clip/far'):
                    values['far'] = float(camera.findtext('clip/far'))
            return values
    raise ValueError(f'No camera sensor{" named " + sensor_name if sensor_name else ""} in {path}')


# ---- The target's shape ----

_points = None


def _node_transform(node):
    """A function applying a glTF node's scale, rotation and translation to a point."""
    sx, sy, sz = node.get('scale', (1, 1, 1))
    qx, qy, qz, qw = node.get('rotation', (0, 0, 0, 1))
    tx, ty, tz = node.get('translation', (0, 0, 0))
    if 'matrix' in node:
        m = node['matrix']  # column-major
        return lambda p: (m[0] * p[0] + m[4] * p[1] + m[8] * p[2] + m[12], m[1] * p[0] + m[5] * p[1] + m[9] * p[2] + m[13],
                          m[2] * p[0] + m[6] * p[1] + m[10] * p[2] + m[14])

    def apply(p):
        x, y, z = p[0] * sx, p[1] * sy, p[2] * sz
        cx, cy, cz = 2 * (qy * z - qz * y), 2 * (qz * x - qx * z), 2 * (qx * y - qy * x)
        return (x + qw * cx + qy * cz - qz * cy + tx, y + qw * cy + qz * cx - qx * cz + ty,
                z + qw * cz + qx * cy - qy * cx + tz)
    return apply


def _read_glb(path):
    """Every triangle in a .glb file, in the file's scene frame, as a list of (a, b, c) points."""
    data = path.read_bytes()
    length = struct.unpack_from('<I', data, 12)[0]
    gltf = json.loads(data[20:20 + length])
    start = 20 + length
    binary = data[start + 8:start + 8 + struct.unpack_from('<I', data, start)[0]]

    def accessor(index):
        a = gltf['accessors'][index]
        view = gltf['bufferViews'][a['bufferView']]
        offset = view.get('byteOffset', 0) + a.get('byteOffset', 0)
        width = {'SCALAR': 1, 'VEC2': 2, 'VEC3': 3}[a['type']]
        code = {5126: 'f', 5125: 'I', 5123: 'H', 5121: 'B'}[a['componentType']]
        size = array(code).itemsize
        stride = view.get('byteStride', size * width)
        values = array(code)
        if stride == size * width:
            values.frombytes(binary[offset:offset + a['count'] * stride])
        else:
            for i in range(a['count']):
                values.frombytes(binary[offset + i * stride:offset + i * stride + size * width])
        return values, width

    triangles = []

    def visit(index, transforms):
        node = gltf['nodes'][index]
        transforms = [_node_transform(node)] + transforms
        if 'mesh' in node:
            for primitive in gltf['meshes'][node['mesh']]['primitives']:
                if primitive.get('mode', 4) != 4:
                    continue
                flat, _ = accessor(primitive['attributes']['POSITION'])
                points = []
                for i in range(0, len(flat), 3):
                    p = (flat[i], flat[i + 1], flat[i + 2])
                    for t in transforms:
                        p = t(p)
                    points.append(p)
                indices = accessor(primitive['indices'])[0] if 'indices' in primitive else range(len(points))
                triangles.extend((points[indices[i]], points[indices[i + 1]], points[indices[i + 2]])
                                 for i in range(0, len(indices) - 2, 3))
        for child in node.get('children', ()):
            visit(child, transforms)

    for root in gltf['scenes'][gltf.get('scene', 0)]['nodes']:
        visit(root, [])
    return triangles


def target_points():
    """TARGET_POINTS points spread over the target's surface by area, in the frame of its model in Gazebo.

    The mesh's own extremes are added, so the outline of the points is the outline of the mesh.
    """
    global _points
    if _points is None:
        m = gw.TARGET
        c, s = math.cos(m.roll), math.sin(m.roll)

        def to_model(p):  # the visual's roll about x, then the scale
            return (p[0] * m.scale, (c * p[1] - s * p[2]) * m.scale, (s * p[1] + c * p[2]) * m.scale)

        triangles = [tuple(to_model(p) for p in t) for t in _read_glb(gw.ROOT / m.path)]
        totals, total = [], 0.0
        for a, b, c_ in triangles:
            u = (b[0] - a[0], b[1] - a[1], b[2] - a[2])
            v = (c_[0] - a[0], c_[1] - a[1], c_[2] - a[2])
            total += math.sqrt((u[1] * v[2] - u[2] * v[1]) ** 2 + (u[2] * v[0] - u[0] * v[2]) ** 2
                               + (u[0] * v[1] - u[1] * v[0]) ** 2)
            totals.append(total)
        rng = random.Random(0)
        points = []
        for _ in range(TARGET_POINTS):
            a, b, c_ = triangles[min(bisect(totals, rng.uniform(0, total)), len(triangles) - 1)]
            r1, r2 = rng.random(), rng.random()
            if r1 + r2 > 1:
                r1, r2 = 1 - r1, 1 - r2
            points.append(tuple(a[k] + r1 * (b[k] - a[k]) + r2 * (c_[k] - a[k]) for k in range(3)))
        corners = [p for t in triangles for p in t]
        for k in range(3):
            points.append(min(corners, key=lambda p: p[k]))
            points.append(max(corners, key=lambda p: p[k]))
        _points = points
    return _points


def target_origin_z(p):
    return p.origin_z if p.origin_z is not None else p.z - p.model.base


def world_points(p):
    """The target's surface points in the world, for the Placed target p."""
    oz = target_origin_z(p)
    out = []
    for q in target_points():
        x, y, z = gw.rotate(q, p.roll, p.pitch, p.yaw)  # roll, pitch, then yaw, as in the world file
        out.append((p.x + x, p.y + y, oz + z))
    return out


def target_centre(p):
    rect = p.rect
    return (rect[0] + rect[2]) / 2, (rect[1] + rect[3]) / 2, (p.z + p.top) / 2


def target_pose(p):
    """Where the target's model origin is in Gazebo: (x, y, z, yaw, pitch, roll)."""
    return p.x, p.y, target_origin_z(p), p.yaw, p.pitch, p.roll


def target_placement(p):
    """'standing', 'lying', 'poking' (out of the furniture it hides in) or 'placed' (at a hand-placed spot)."""
    if p.hiding == 'placed':
        return 'placed'
    if abs(p.pitch) > 0.1:
        return 'lying'
    if p.on is not None and p.on.model in gw.HIDING_SPOTS and gw.HIDING_SPOTS[p.on.model][0].pose == 'poke':
        return 'poking'
    return 'standing'


# ---- The world, as boxes that block the view ----

@dataclass
class Box:
    lo: tuple
    hi: tuple
    name: str
    owner: object = None  # the Placed it comes from, if any


@dataclass
class Scene:
    """What planning needs to know about one generated world."""
    seed: int
    rooms: list
    types: list
    walls: list
    doors: list
    furniture: list
    targets: list  # (room index, Placed)
    boxes: list = field(default_factory=list)
    target_shapes: list = field(default_factory=list)  # world points of each target
    difficulty: str = ''
    grouped: bool = False

    @classmethod
    def build(cls, seed, world, difficulty, grouped):
        rooms, types, walls, doors, furniture, targets, *_ = world
        scene = cls(seed, rooms, types, walls, doors, furniture, targets, difficulty=difficulty, grouped=grouped)
        for wall in walls:
            for (cx, cy, cz), (sx, sy, sz) in gw.wall_boxes(wall, doors):
                scene.boxes.append(Box((cx - sx / 2, cy - sy / 2, cz - sz / 2), (cx + sx / 2, cy + sy / 2, cz + sz / 2),
                                       wall.name))
        for i, items in enumerate(furniture):
            for k, p in enumerate(items):
                bottom = p.z + OPEN_BELOW[p.model] if p.model in OPEN_BELOW else p.z
                scene.boxes.append(Box((p.rect[0], p.rect[1], bottom), (p.rect[2], p.rect[3], p.top),
                                       p.model.name, p))
        for k, (_, p) in enumerate(targets):
            scene.boxes.append(Box((p.rect[0], p.rect[1], p.z), (p.rect[2], p.rect[3], p.top), f'target_{k}', p))
            scene.target_shapes.append(world_points(p))
        return scene

    def room_at(self, x, y):
        for i, r in enumerate(self.rooms):
            if r.x <= x <= r.x + r.w and r.y <= y <= r.y + r.h:
                return i
        return None


def segment_hits(a, b, box):
    """True if the segment from a to b passes through the box (not counting its very ends)."""
    t0, t1 = 1e-4, 1 - 1e-4
    for k in range(3):
        d = b[k] - a[k]
        if abs(d) < EPS:
            if a[k] < box.lo[k] or a[k] > box.hi[k]:
                return False
            continue
        u, v = (box.lo[k] - a[k]) / d, (box.hi[k] - a[k]) / d
        if u > v:
            u, v = v, u
        t0, t1 = max(t0, u), min(t1, v)
        if t0 > t1:
            return False
    return True


def exit_point(point, camera, rect):
    """Where the line from point (inside rect, seen from above) towards camera leaves rect: (t, side normal)."""
    best = (1.0, None)
    for k, (lo, hi) in enumerate(((rect[0], rect[2]), (rect[1], rect[3]))):
        d = camera[k] - point[k]
        if d > EPS:
            t, normal = (hi - point[k]) / d, (1, 0) if k == 0 else (0, 1)
        elif d < -EPS:
            t, normal = (lo - point[k]) / d, (-1, 0) if k == 0 else (0, -1)
        else:
            continue
        if 0 <= t < best[0]:
            best = (t, normal)
    return best


def hidden_by_host(point, camera, p):
    """For a target hiding in furniture: True if that furniture hides this point of it from the camera.

    'above' (beds, the bath): points below the mattress are hidden, and the rest must leave the furniture's footprint
    above its rim. 'below' (tables) is covered by OPEN_BELOW. 'front' (shelves): must leave through the front.
    """
    host, view = p.on, p.view
    rect = host.rect
    if not (rect[0] <= point[0] <= rect[2] and rect[1] <= point[1] <= rect[3]):
        return False
    if view[0] == 'above':
        if len(view) >= 4:  # a hand-placed spot: (rule, camera above, hidden below, rim)
            surface, rim = view[2], view[3]
        else:
            spot = gw.HIDING_SPOTS[host.model][0]
            surface = host.z + spot.z[0] if spot.pose == 'poke' else -1.0
            rim = surface if spot.pose == 'poke' else host.top
        if point[2] < surface:
            return True
        t, _ = exit_point(point, camera, rect)
        return point[2] + t * (camera[2] - point[2]) < rim
    if view[0] == 'front':
        _, _, _, fx, fy = view
        t, normal = exit_point(point, camera, rect)
        return normal is None or normal[0] * fx + normal[1] * fy < 0.7
    return False


# ---- Views ----

@dataclass
class TargetView:
    """One target as one view sees it, from the world's geometry."""
    index: int
    distance: float
    in_frame: float  # share of its surface points inside the image
    visible: float  # share of its surface points inside the image and not hidden
    occluded: float  # share of its in-frame points hidden by something
    box: tuple  # (x0, y0, x1, y1) px around its visible points, or None
    outline: tuple  # (x0, y0, x1, y1) px around all of it, hidden or not, clipped to the image; None if out of view
    occluders: list
    angle: str
    labelled: bool = False

    @property
    def ambiguous(self):
        return self.visible > 0 and not self.labelled


@dataclass
class View:
    """A drone pose and what its camera sees."""
    drone: tuple  # (x, y, z, yaw) of the drone's centre
    camera: tuple  # (x, y, z) of the camera
    yaw: float
    pitch: float  # below flat
    room: int
    targets: list = field(default_factory=list)  # TargetView of every target that is at least partly in frame
    lookalike: str = None
    tags: list = field(default_factory=list)  # 'category:bin'
    kind: str = 'ambiguous'  # 'positive', 'negative' or 'ambiguous'

    @property
    def labelled(self):
        return [t for t in self.targets if t.labelled]


def camera_axes(yaw, pitch):
    """Forward, left and up unit vectors of a camera turned by yaw and tilted down by pitch."""
    cy, sy, cp, sp = math.cos(yaw), math.sin(yaw), math.cos(pitch), math.sin(pitch)
    return (cp * cy, cp * sy, -sp), (-sy, cy, 0.0), (sp * cy, sp * sy, cp)


def projector(camera_pos, yaw, pitch, cam):
    """A function from a world point to (u, v) pixels and depth, or None if behind the camera's near plane."""
    f, l, u = camera_axes(yaw, pitch)
    focal, cx, cy = cam.focal, cam.width / 2, cam.height / 2
    ox, oy, oz = camera_pos

    def project(p):
        dx, dy, dz = p[0] - ox, p[1] - oy, p[2] - oz
        depth = dx * f[0] + dy * f[1] + dz * f[2]
        if depth < cam.near:
            return None
        return (cx - focal * (dx * l[0] + dy * l[1]) / depth,
                cy - focal * (dx * u[0] + dy * u[1] + dz * u[2]) / depth, depth)
    return project


def clip_box(us, vs, cam):
    x0, x1 = max(min(us), 0.0), min(max(us), float(cam.width))
    y0, y1 = max(min(vs), 0.0), min(max(vs), float(cam.height))
    return (x0, y0, x1, y1) if x1 > x0 and y1 > y0 else None


def angle_bin(camera_pos, p):
    """Which side of the target the camera is on, as one of ANGLES."""
    cx, cy, _ = target_centre(p)
    bearing = math.atan2(camera_pos[1] - cy, camera_pos[0] - cx) - (p.yaw + TARGET_FRONT_YAW)
    k = round((bearing % (2 * math.pi)) / (math.pi / 4)) % 8
    return ANGLES[k]  # counter-clockwise from the face, so +90 degrees is the target's left


def see_target(scene, index, camera_pos, project, cam, min_box):
    """How a view sees one target, or None if none of it is in frame."""
    p = scene.targets[index][1]
    corners = [project((x, y, z)) for x in p.rect[0::2] for y in p.rect[1::2] for z in (p.z, p.top)]
    if all(c is None for c in corners):
        return None
    if all(c is not None for c in corners) and (all(c[0] < 0 for c in corners) or all(c[0] > cam.width for c in corners)
                                                or all(c[1] < 0 for c in corners)
                                                or all(c[1] > cam.height for c in corners)):
        return None  # quick test: wholly to one side of the image
    points = scene.target_shapes[index]
    projected = [project(q) for q in points]
    front = [(q, uv) for q, uv in zip(points, projected) if uv and uv[2] <= cam.far]
    in_frame = [(q, uv) for q, uv in front if 0 <= uv[0] <= cam.width and 0 <= uv[1] <= cam.height]
    if not in_frame:
        return None
    centre = target_centre(p)
    lo = [min(camera_pos[k], min(q[k] for q in points)) for k in range(3)]
    hi = [max(camera_pos[k], max(q[k] for q in points)) for k in range(3)]
    # A bed, bath or shelf the target hides in has its own rule instead of its box. A table's top still counts.
    # A hand-placed 'open' spot ignores its furniture's box (which holds it), and the rendered images decide.
    host_rule = p.on is not None and p.view is not None and p.view[0] in ('above', 'front')
    skip_host = host_rule or (p.on is not None and p.view is not None and p.view[0] == 'open')
    boxes = [b for b in scene.boxes if b.owner is not p and not (skip_host and b.owner is p.on)
             and all(b.lo[k] <= hi[k] and b.hi[k] >= lo[k] for k in range(3))]
    blockers = {}

    def hidden(q):
        if host_rule and hidden_by_host(q, camera_pos, p):
            blockers[p.on.model.name] = blockers.get(p.on.model.name, 0) + 1
            return True
        for b in boxes:
            if segment_hits(camera_pos, q, b):
                blockers[b.name] = blockers.get(b.name, 0) + 1
                return True
        return False

    shown = [(q, uv) for q, uv in front if not hidden(q)]
    seen = [uv for q, uv in shown if 0 <= uv[0] <= cam.width and 0 <= uv[1] <= cam.height]
    box = clip_box([uv[0] for _, uv in shown], [uv[1] for _, uv in shown], cam) if seen else None
    outline = clip_box([uv[0] for _, uv in front], [uv[1] for _, uv in front], cam)
    n = len(points)
    view = TargetView(index, math.dist(camera_pos, centre), len(in_frame) / n, len(seen) / n,
                      1 - len(seen) / len(in_frame), box, outline,
                      sorted(blockers, key=blockers.get, reverse=True), angle_bin(camera_pos, p))
    view.labelled = box is not None and max(box[2] - box[0], box[3] - box[1]) >= min_box
    return view


def position_tags(scene, index):
    """Where the target is in its room, as POSITIONS. It can be more than one, or none."""
    room_index, p = scene.targets[index]
    room = scene.rooms[room_index]
    x, y, _ = target_centre(p)
    half = gw.WALL_THICKNESS / 2
    gaps_x = (x - room.x - half, room.x + room.w - half - x)
    gaps_y = (y - room.y - half, room.y + room.h - half - y)
    tags = []
    if min(gaps_x + gaps_y) >= CENTRE_DISTANCE:
        tags.append('centre')
    if min(gaps_x + gaps_y) < WALL_DISTANCE:
        tags.append('wall')
    if min(gaps_x) < CORNER_DISTANCE and min(gaps_y) < CORNER_DISTANCE:
        tags.append('corner')
    for d in scene.doors:
        if room_index not in (d.a, d.b):
            continue
        dx, dy = (d.coord, d.centre) if d.axis == 'x' else (d.centre, d.coord)
        if math.hypot(x - dx, y - dy) < DOOR_DISTANCE:
            tags.append('door')
            break
    beds = (fc.BED, fc.SINGLE_BED)
    if (p.on is not None and p.on.model in beds) or any(
            q.model in beds and gw.distance_to_rect(x, y, q.rect) < BED_DISTANCE for q in scene.furniture[room_index]):
        tags.append('bed')
    return tags


def distance_bin(distance, bins):
    return DISTANCES[0] if distance < bins[0] else DISTANCES[1] if distance < bins[1] else DISTANCES[2]


def lookalike_in_view(scene, camera_pos, project, cam):
    """The nearest lookalike prop whose middle is in the image and in plain sight, or None."""
    found = []
    for items in scene.furniture:
        for p in items:
            if p.model not in LOOKALIKES:
                continue
            middle = ((p.rect[0] + p.rect[2]) / 2, (p.rect[1] + p.rect[3]) / 2, (p.z + p.top) / 2)
            distance = math.dist(camera_pos, middle)
            uv = project(middle)
            if (distance > LOOKALIKE_DISTANCE or uv is None or not 0.05 * cam.width <= uv[0] <= 0.95 * cam.width
                    or not 0.05 * cam.height <= uv[1] <= 0.95 * cam.height):
                continue
            if any(segment_hits(camera_pos, middle, b) for b in scene.boxes
                   if b.owner is not p and (p.on is None or b.owner is not p.on)):
                continue
            found.append((distance, p.model.name))
    return min(found)[1] if found else None


def evaluate(scene, view, cam, settings):
    """Fill in what the view sees, its kind and its tags."""
    project = projector(view.camera, view.yaw, view.pitch, cam)
    view.targets = [t for t in (see_target(scene, k, view.camera, project, cam, settings.min_box)
                                for k in range(len(scene.targets))) if t]
    tags = []
    if any(t.ambiguous for t in view.targets):
        view.kind = 'ambiguous'
    elif view.labelled:
        view.kind = 'positive'
        tags = view_tags(scene, view, settings)
    else:
        view.kind = 'negative'
        view.lookalike = lookalike_in_view(scene, view.camera, project, cam)
        tags = ['negative:lookalike' if view.lookalike else 'negative:empty']
    view.tags = tags
    return view


def view_tags(scene, view, settings):
    """The category bins a view counts towards, from its labelled targets and where the drone is."""
    tags = set()
    for t in view.labelled:
        tags.add(f'angle:{t.angle}')
        tags.add(f'distance:{distance_bin(t.distance, settings.distance_bins)}')
        tags.update(f'position:{tag}' for tag in position_tags(scene, t.index))
        if t.occluded >= OCCLUDED_SHARE and t.occluders:
            tags.add('occluded:occluded')
    if len(view.labelled) >= 2:
        tags.add('multiple:multiple')
    if view.room is not None:
        tags.add(f'background:{scene.types[view.room]}')
    return sorted(tags)


# ---- Choosing drone poses ----

def drone_fits(scene, x, y, z, room):
    r = scene.rooms[room]
    m = gw.WALL_THICKNESS / 2 + DRONE_CLEARANCE
    if not (r.x + m <= x <= r.x + r.w - m and r.y + m <= y <= r.y + r.h - m):
        return False
    if z > gw.WALL_HEIGHT - CEILING_GAP:
        return False
    for p in scene.furniture[room] + [p for i, p in scene.targets if i == room]:
        if p.z - DRONE_CLEARANCE < z < p.top + DRONE_CLEARANCE and gw.distance_to_rect(x, y, p.rect) < DRONE_CLEARANCE:
            return False
    return True


def make_view(scene, cam, x, y, z, yaw, pitch, room):
    """The view from a drone at (x, y, z) facing yaw, its gimbal at pitch below flat."""
    mx, my, mz = cam.mount
    c, s = math.cos(yaw), math.sin(yaw)
    camera = (x + c * mx - s * my, y + s * mx + c * my, z + mz)
    return View((x, y, z, yaw), camera, yaw, pitch, room)


def aimed_view(scene, cam, settings, goal, rooms, rng, distance_range):
    """A view from a free spot in one of rooms, distance_range from goal (x, y, z), with goal somewhere in frame."""
    gx, gy, gz = goal
    for _ in range(VIEW_ATTEMPTS):
        z = rng.uniform(*cam.altitude)
        camera_z = z + cam.mount[2]
        d = rng.uniform(*distance_range)
        flat = math.sqrt(max(d * d - (camera_z - gz) ** 2, 0.04))
        angle = rng.uniform(0, 2 * math.pi)
        x, y = gx + flat * math.cos(angle), gy + flat * math.sin(angle)
        room = scene.room_at(x, y)
        if room not in rooms or not drone_fits(scene, x, y, z, room):
            continue
        bearing = math.atan2(gy - y, gx - x)
        elevation = math.atan2(camera_z - gz, flat)  # below flat
        yaw = bearing + rng.uniform(-AIM_SPREAD, AIM_SPREAD) * cam.fov / 2
        pitch = elevation + rng.uniform(-AIM_SPREAD, AIM_SPREAD) * cam.vertical_fov / 2
        pitch = min(max(pitch, cam.pitch[0]), cam.pitch[1])
        return make_view(scene, cam, x, y, z, yaw, pitch, room)
    return None


def random_view(scene, cam, rng):
    weights = [r.w * r.h for r in scene.rooms]
    for _ in range(VIEW_ATTEMPTS):
        room = rng.choices(range(len(scene.rooms)), weights)[0]
        r = scene.rooms[room]
        x, y, z = rng.uniform(r.x, r.x + r.w), rng.uniform(r.y, r.y + r.h), rng.uniform(*cam.altitude)
        if drone_fits(scene, x, y, z, room):
            return make_view(scene, cam, x, y, z, rng.uniform(-math.pi, math.pi), rng.uniform(*cam.pitch), room)
    return None


def neighbours(scene, room):
    """The room and the rooms a door leads to from it, as a drone may look through a doorway."""
    return {room} | {d.b if d.a == room else d.a for d in scene.doors if room in (d.a, d.b)}


def candidate_views(scene, cam, settings):
    """Every view worth considering in one world, worked out and tagged."""
    rng = random.Random(f'{scene.seed}:target_views')
    views = []
    edges = (0.3,) + settings.distance_bins + (settings.max_distance,)
    for k, (room, p) in enumerate(scene.targets):
        for n in range(AIMED_VIEWS):
            band = n % 3  # the same number of tries at each distance
            v = aimed_view(scene, cam, settings, target_centre(p), neighbours(scene, room), rng,
                           (edges[band], edges[band + 1]))
            if v:
                views.append(v)
    for (k1, (r1, p1)), (k2, (r2, p2)) in ((a, b) for i, a in enumerate(enumerate(scene.targets))
                                           for b in list(enumerate(scene.targets))[i + 1:]):
        c1, c2 = target_centre(p1), target_centre(p2)
        if r1 != r2 or math.dist(c1, c2) > settings.max_distance / 2:
            continue
        middle = tuple((a + b) / 2 for a, b in zip(c1, c2))
        spread = math.dist(c1, c2) / 2 / math.tan(cam.fov * AIM_SPREAD)  # far enough back to fit both in
        for _ in range(GROUP_VIEWS):
            v = aimed_view(scene, cam, settings, middle, neighbours(scene, r1), rng,
                           (max(spread, 0.8), max(spread, 0.8) + 3.0))
            if v:
                views.append(v)
    lookalikes = [(i, p) for i, items in enumerate(scene.furniture) for p in items if p.model in LOOKALIKES]
    rng.shuffle(lookalikes)
    for room, p in lookalikes[:MAX_LOOKALIKES]:
        middle = ((p.rect[0] + p.rect[2]) / 2, (p.rect[1] + p.rect[3]) / 2, (p.z + p.top) / 2)
        for _ in range(LOOKALIKE_VIEWS):
            v = aimed_view(scene, cam, settings, middle, {room}, rng, (0.8, LOOKALIKE_DISTANCE))
            if v:
                views.append(v)
    for _ in range(RANDOM_VIEWS):
        v = random_view(scene, cam, rng)
        if v:
            views.append(v)
    return [evaluate(scene, v, cam, settings) for v in views]


# ---- Quotas ----

@dataclass
class TargetSettings:
    """Options for the target mode that planning needs."""
    distance_bins: tuple = DEFAULT_DISTANCE_BINS
    max_distance: float = DEFAULT_MAX_DISTANCE
    min_box: float = DEFAULT_MIN_BOX
    per_world: int = DEFAULT_PER_WORLD


def share_out(number, weights):
    """number split in proportion to weights, as whole numbers that add up to it (largest remainders first)."""
    total = sum(weights)
    exact = [number * w / total for w in weights]
    parts = [math.floor(e) for e in exact]
    for i in sorted(range(len(exact)), key=lambda i: parts[i] - exact[i])[:number - sum(parts)]:
        parts[i] += 1
    return parts


class Quotas:
    """How many images each category bin needs in one split, and how many it has.

    Each kind of image (with targets, or without) has a total. Once it is reached, more of that kind are only taken
    while one of its bins is still short, up to OVERFLOW more, so a hard-to-find bin can still catch up.
    """

    def __init__(self, total, quotas, share):
        """total and quotas are for the whole dataset; share is this split's part of it (0.8 for 80%)."""
        self.total = round(total * share)
        negatives = min(round(quotas['negative'] * share), self.total)
        self.totals = {'positive': self.total - negatives, 'negative': negatives}
        self.needed = {}
        for name, (bins, _) in CATEGORIES.items():
            weights = [NEGATIVE_SHARES[b] if name == 'negative' else 1 for b in bins]
            number = negatives if name == 'negative' else round(quotas[name] * share)
            for b, n in zip(bins, share_out(number, weights)):
                self.needed[f'{name}:{b}'] = n
        self.have = {tag: 0 for tag in self.needed}
        self.counts = {'positive': 0, 'negative': 0}

    @property
    def positives(self):
        return self.counts['positive']

    @property
    def negatives(self):
        return self.counts['negative']

    @property
    def positive_total(self):
        return self.totals['positive']

    @property
    def negative_total(self):
        return self.totals['negative']

    def add(self, kind, tags):
        self.counts[kind] += 1
        for tag in tags:
            self.have[tag] = self.have.get(tag, 0) + 1

    def short(self, kind, have=None):
        """Bins of this kind of image that are below their quota."""
        have = self.have if have is None else have
        return [tag for tag, need in self.needed.items()
                if (tag.startswith('negative:') == (kind == 'negative')) and have.get(tag, 0) < need]

    def wanted(self, kind, have=None, counts=None):
        """0: no more of this kind; 1: more are wanted; 2: only ones that fill a short bin."""
        counts = self.counts if counts is None else counts
        if counts[kind] < self.totals[kind]:
            return 1
        if counts[kind] < self.totals[kind] * (1 + OVERFLOW) and self.short(kind, have):
            return 2
        return 0

    @property
    def done(self):
        return not self.wanted('positive') and not self.wanted('negative')

    def score(self, view, have=None, counts=None):
        """How useful a view is now: unmet quotas count most, then bins that are behind the rest. 0 if not wanted."""
        have = self.have if have is None else have
        if view.kind == 'ambiguous':
            return 0.0
        wanted = self.wanted(view.kind, have, counts)
        if not wanted:
            return 0.0
        filling = sum(10 * max(self.needed.get(tag, 0) - have.get(tag, 0), 0) / self.needed[tag]
                      for tag in view.tags if self.needed.get(tag))
        if wanted == 2:
            return filling
        balance = sum(self.needed[tag] / (self.needed[tag] + have.get(tag, 0))
                      for tag in view.tags if self.needed.get(tag))
        return 0.01 + filling + balance  # any wanted image is worth something, once every quota is met

    def choose(self, views, per_world):
        """The views to take in one world, best first, and their total score."""
        have, counts = dict(self.have), dict(self.counts)
        chosen, total, per_target = [], 0.0, {}
        pool = list(views)
        while len(chosen) < per_world:
            best, best_score = None, 0.0
            for v in pool:
                if any(per_target.get(t.index, 0) >= MAX_PER_TARGET for t in v.labelled):
                    continue
                if v.kind == 'negative' and sum(c.kind == 'negative' for c in chosen) >= (per_world + 1) // 2:
                    continue
                if any(math.dist(v.drone[:3], c.drone[:3]) < MIN_SEPARATION
                       and abs((v.yaw - c.yaw + math.pi) % (2 * math.pi) - math.pi) < MIN_TURN for c in chosen):
                    continue
                s = self.score(v, have, counts)
                if s > best_score:
                    best, best_score = v, s
            if best is None:
                break
            chosen.append(best)
            pool.remove(best)
            total += best_score
            for tag in best.tags:
                have[tag] = have.get(tag, 0) + 1
            counts[best.kind] += 1
            for t in best.labelled:
                per_target[t.index] = per_target.get(t.index, 0) + 1
        return chosen, total

    def report(self):
        """Rows of (category, bin, have, needed)."""
        return [(tag.split(':')[0], tag.split(':')[1], self.have.get(tag, 0), need) for tag, need in self.needed.items()]
