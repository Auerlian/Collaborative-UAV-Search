"""Capture training images from generated worlds, using Gazebo cameras.

Examples, with ROS 2 sourced:
  python3 capture_dataset.py objects --count 200                         every model
  python3 capture_dataset.py objects --assets Sofa "Dining Chair" --count 200
  python3 capture_dataset.py rooms --types bedroom kitchen --count 100 --split test
  python3 capture_dataset.py rooms --count 20 --camera-height 1.0 --pitch 20 --plan-only
  python3 capture_dataset.py targets --drone-sdf drone.sdf                 YOLO dataset of the search targets

Seeds 0-39999 are for training, 40000-49999 for validation and 50000 upwards for testing. A seed in
used_seeds.txt is never captured again, so no world appears twice across runs, modes or splits.
objects and rooms save images to <output>/<split>/<mode>/<class>/, with one line per image in
<output>/<split>/metadata.jsonl. targets saves a YOLO dataset to <output>/targets/ (see target_mode).
"""
import argparse
from dataclasses import dataclass
import itertools
import json
import math
import os
from pathlib import Path
import random
import shutil
import signal
import struct
import subprocess
import tempfile
import time
import xml.etree.ElementTree as ET
import zlib

from furniture_catalogue import CATALOGUE
import generate_world as gw
import target_mode as tm


ROOT = Path(__file__).resolve().parent
USED_SEEDS_FILE = ROOT / 'used_seeds.txt'
VAL_SEED_START = 40000  # seeds below this are for training
TEST_SEED_START = 50000  # seeds from VAL_SEED_START up to this are for validation, the rest for testing
SPLITS = ('train', 'val', 'test')

WORLD_NAME = 'generated_world'
CAMERA_NAME = 'capture_camera'
CAMERA_TOPIC = f'/{CAMERA_NAME}/image'
CAMERA_RATE = 5  # images per simulated second
# Defaults match the drone's camera in drone.sdf.
DEFAULT_IMAGE_SIZE = (320, 240)
DEFAULT_FOV = math.degrees(1.2)
DEFAULT_PITCH = math.degrees(0.35)
DEFAULT_HEIGHTS = (0.5, 1.8)
CAMERA_MARGIN = 0.2  # the camera stays this far from walls and from furniture it is not above
OBJECT_MIN_FILL = 0.3  # an object's largest side spans this share of the image width, or up to the max
OBJECT_MAX_FILL = 0.8
VIEW_ATTEMPTS = 50  # random camera positions tried for each shot
SCAN_SEEDS = 3000  # unused seeds planned before capture starts, to choose the most useful worlds from
MAX_SCAN_BATCHES = 5  # give up if this many batches of seeds offer nothing still needed
TOP_UP = 8  # images of each object allowed for a rare class (at most one per world), instead of --per-target
SETTLE_FRAMES = 3  # frames discarded after moving the camera, as they may show the old view
FRAME_TIMEOUT = 120.0  # seconds; rendering without a GPU is slow
LOAD_TIMEOUT = 900.0  # seconds; the first run also downloads the furniture from Gazebo Fuel
POSE_TIMEOUT_MS = 5000


@dataclass
class Camera:
    width: int
    height: int
    fov: float  # horizontal, radians
    pitch: tuple  # (min, max) radians below flat, or None to aim at the object
    heights: tuple  # (min, max) metres above the floor

    @property
    def vertical_fov(self):
        return 2 * math.atan(math.tan(self.fov / 2) * self.height / self.width)


@dataclass
class Shot:
    """One image to take: the camera pose, and what the image is of."""
    label: str
    room: int
    room_type: str
    target_name: str  # the room or furniture model's name in the world
    x: float
    y: float
    z: float
    yaw: float
    pitch: float
    search_targets: int = 0  # how many search targets are in the room
    position: dict = None  # where the subject is, as generate_world.py prints it (see subject_position)


def subject_position(x, y, width=None, depth=None):
    """The subject's position in metres, rounded like generate_world.py's output.

    For an object, x and y are its model's origin, as printed for each target. For a room, they are its corner
    with the lowest x and y, plus its size, as printed for each room.
    """
    position = {'x': round(x, 2), 'y': round(y, 2)}
    if width is not None:
        position.update(width=round(width, 2), depth=round(depth, 2))
    return position


def sees_hidden(x, y, z, tx, ty, tz, placed):
    """For a target hidden in furniture, True if a camera at (x, y, z) is where its hiding spot can be seen from."""
    view, host = placed.view, placed.on
    if view[0] == 'open':  # a hand-placed spot: only count views from above its furniture
        return z > host.top
    if view[0] == 'above':
        return z > view[1]
    if view[0] == 'front':
        _, hx, hy, fx, fy = view
        return (x - hx) * fx + (y - hy) * fy > 0.3
    for step in range(1, 20):  # 'below': the line of sight must pass under the furniture's top
        f = step / 20
        px, py, pz = x + f * (tx - x), y + f * (ty - y), z + f * (tz - z)
        if host.rect[0] <= px <= host.rect[2] and host.rect[1] <= py <= host.rect[3] and pz >= view[1]:
            return False
    return True


def read_used_seeds(path):
    if not path.exists():
        return set()
    return {int(line) for line in path.read_text().split()}


def seeds_for_split(split):
    """Every seed the split may use, lowest first. The test range has no upper limit."""
    seed, end = {'train': (0, VAL_SEED_START), 'val': (VAL_SEED_START, TEST_SEED_START),
                 'test': (TEST_SEED_START, None)}[split]
    while end is None or seed < end:
        yield seed
        seed += 1


def furniture_in_way(x, y, z, items, skip=None):
    """True if the point is within CAMERA_MARGIN of a piece of furniture, counting its height."""
    return any(p is not skip and p.z - CAMERA_MARGIN < z < p.top + CAMERA_MARGIN
               and gw.distance_to_rect(x, y, p.rect) < CAMERA_MARGIN for p in items)


def line_of_sight(x, y, z, tx, ty, tz, items, target):
    """True if no furniture lies between the camera and the point it looks at.

    The target and what it stands on are ignored, since a stand's box can rise above its top surface (a tap).
    """
    for step in range(1, 20):
        f = step / 20
        px, py, pz = x + f * (tx - x), y + f * (ty - y), z + f * (tz - z)
        for p in items:
            if (p is not target and p is not target.on and p.z <= pz < p.top
                    and p.rect[0] <= px <= p.rect[2] and p.rect[1] <= py <= p.rect[3]):
                return False
    return True


def inside_room(room):
    m = gw.WALL_THICKNESS / 2 + CAMERA_MARGIN
    return room.x + m, room.y + m, room.x + room.w - m, room.y + room.h - m


def plan_object_shot(room, room_index, kind, placed, name, items, camera, rng):
    """A camera pose in the room that sees the piece of furniture placed, or None."""
    x0, y0, x1, y1 = inside_room(room)
    rect = placed.rect
    tx, ty, tz = (rect[0] + rect[2]) / 2, (rect[1] + rect[3]) / 2, (placed.z + placed.top) / 2
    if placed.view and placed.view[0] == 'above':
        tz = placed.top - 0.05  # aim at the part that shows: a head out of a bed, or over the side of the bath
    largest = max(rect[2] - rect[0], rect[3] - rect[1], placed.top - placed.z)
    near = largest / (2 * math.tan(camera.fov * OBJECT_MAX_FILL / 2))
    far = largest / (2 * math.tan(camera.fov * OBJECT_MIN_FILL / 2))
    for _ in range(VIEW_ATTEMPTS):
        z = rng.uniform(*camera.heights)
        angle, distance = rng.uniform(0, 2 * math.pi), rng.uniform(near, far)
        x, y = tx + distance * math.cos(angle), ty + distance * math.sin(angle)
        if not (x0 <= x <= x1 and y0 <= y <= y1) or furniture_in_way(x, y, z, items):
            continue
        aim = math.atan2(z - tz, distance)
        pitch = aim if camera.pitch is None else rng.uniform(*camera.pitch)
        if abs(pitch - aim) > 0.4 * camera.vertical_fov or abs(pitch) >= math.pi / 2:
            continue  # with a fixed pitch the object would be too near the edge of the image
        if placed.view and not sees_hidden(x, y, z, tx, ty, tz, placed):
            continue
        if line_of_sight(x, y, z, tx, ty, tz, items, placed):
            yaw = math.atan2(ty - y, tx - x)
            return Shot(placed.model.name, room_index, kind, name, x, y, z, yaw, pitch,
                        position=subject_position(placed.x, placed.y))
    return None


def plan_room_shot(room, room_index, kind, items, camera, rng):
    """A camera pose in the room looking across it towards the far side, or None."""
    x0, y0, x1, y1 = inside_room(room)
    cx, cy = room.x + room.w / 2, room.y + room.h / 2
    pitch_range = camera.pitch or (math.radians(DEFAULT_PITCH),) * 2
    for _ in range(VIEW_ATTEMPTS):
        x, y, z = rng.uniform(x0, x1), rng.uniform(y0, y1), rng.uniform(*camera.heights)
        if furniture_in_way(x, y, z, items):
            continue
        if math.hypot(cx - x, cy - y) < 0.5:
            yaw = rng.uniform(-math.pi, math.pi)  # at the centre, so any direction looks across the room
        else:
            yaw = math.atan2(cy - y, cx - x) + rng.uniform(-0.3, 0.3)
        return Shot(kind, room_index, kind, f'room_{room_index}', x, y, z, yaw, rng.uniform(*pitch_range),
                    position=subject_position(room.x, room.y, room.w, room.h))
    return None


def plan_shots(seed, rooms, types, furniture, targets, mode, needed, per_target, camera):
    """Choose the images to take in one world, without taking more of a class than are still needed.

    per_target is the most images of each object or room: one number for every class, or a dict by class.

    In objects mode the search targets are a class too, labelled 'Target'. Targets also block the
    camera's view and position like furniture does.
    """
    rng = random.Random(f'{seed}:capture')
    remaining = dict(needed)
    shots = []

    def add(label, make_shot):
        for _ in range(per_target if isinstance(per_target, int) else per_target.get(label, 0)):
            if remaining.get(label, 0) > 0:
                shot = make_shot()
                if shot:
                    shots.append(shot)
                    remaining[label] -= 1

    for i, (room, kind, items) in enumerate(zip(rooms, types, furniture)):
        in_room = [(f'target_{k}', p) for k, (r, p) in enumerate(targets) if r == i]
        obstacles = items + [p for _, p in in_room]
        first = len(shots)
        if mode == 'rooms':
            add(kind, lambda: plan_room_shot(room, i, kind, obstacles, camera, rng))
        else:
            subjects = [(f'room_{i}_{p.model.name.lower().replace(" ", "_")}_{k}', p) for k, p in enumerate(items)]
            for name, placed in subjects + in_room:
                add(placed.model.name, lambda: plan_object_shot(room, i, kind, placed, name, obstacles, camera, rng))
        for shot in shots[first:]:
            shot.search_targets = len(in_room)
    return shots


def write_png(path, width, height, step, data):
    """Save RGB8 image data as a PNG, using only the standard library."""
    rows = b''.join(b'\x00' + bytes(data[y * step:y * step + width * 3]) for y in range(height))

    def chunk(tag, body):
        return struct.pack('>I', len(body)) + tag + body + struct.pack('>I', zlib.crc32(tag + body))

    path.write_bytes(b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', struct.pack('>IIBBBBB', width, height, 8, 2, 0, 0, 0))
                     + chunk(b'IDAT', zlib.compress(rows)) + chunk(b'IEND', b''))


def camera_model(camera):
    """The camera as an SDF model: static and with no collision, so nothing can bump it."""
    model = ET.Element('model', name=CAMERA_NAME)
    gw.sub(model, 'static', 'true')
    gw.sub(model, 'pose', '0 0 1 0 0 0')
    link = gw.sub(model, 'link', name='link')
    sensor = gw.sub(link, 'sensor', name='camera', type='camera')
    gw.sub(sensor, 'topic', CAMERA_TOPIC)
    gw.sub(sensor, 'update_rate', str(CAMERA_RATE))
    gw.sub(sensor, 'always_on', '1')
    settings = gw.sub(sensor, 'camera')
    gw.sub(settings, 'horizontal_fov', f'{camera.fov:.5f}')
    image = gw.sub(settings, 'image')
    gw.sub(image, 'width', str(camera.width))
    gw.sub(image, 'height', str(camera.height))
    clip = gw.sub(settings, 'clip')
    gw.sub(clip, 'near', str(getattr(camera, 'near', 0.05)))
    gw.sub(clip, 'far', str(getattr(camera, 'far', 40)))
    return model


def quaternion(yaw, pitch, roll=0.0):
    """(x, y, z, w) for roll about x, then pitch about y (down, for a camera), then yaw about z."""
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy,
            cr * cp * cy + sr * sp * sy)


class Capture:
    """A ROS bridge and image subscriber that stay up while Gazebo is restarted for each world."""

    def __init__(self, env, render_engine=None):
        import rclpy  # imported here so --plan-only works on machines without ROS
        self.rclpy = rclpy
        self.env = env
        self.render_engine = render_engine
        rclpy.init()
        self.node = rclpy.create_node('capture_dataset')
        from sensor_msgs.msg import Image
        self.frames = 0
        self.latest = None
        # A ROS topic of this capture's own. GZ_PARTITION keeps each capture's Gazebo apart, but ROS topics are
        # shared by every process on the machine: on the plain camera topic, a capture also receives the images of
        # any other capture, or of a camera bridge left running, and saves another world's view under its labels.
        self.topic = f'/capture_dataset_{os.getpid()}/image'
        self.node.create_subscription(Image, self.topic, self.on_image, 10)
        self.bridge = subprocess.Popen(
            ['ros2', 'run', 'ros_gz_bridge', 'parameter_bridge', f'{CAMERA_TOPIC}@sensor_msgs/msg/Image[gz.msgs.Image',
             '--ros-args', '-r', f'{CAMERA_TOPIC}:={self.topic}'],
            env=env, stdout=subprocess.DEVNULL, start_new_session=True)
        self.bridge.own_group = True  # so stop() also ends the bridge that `ros2 run` starts

    def on_image(self, message):
        self.frames += 1
        self.latest = message

    def drain(self):
        """Throw away any frames still queued from the previous world."""
        deadline = time.monotonic() + 1.0
        while time.monotonic() < deadline:
            self.rclpy.spin_once(self.node, timeout_sec=0.05)

    def next_frame(self, skip=0, timeout=FRAME_TIMEOUT):
        """Wait for a new frame, ignoring the first skip of them."""
        self.frames = 0
        deadline = time.monotonic() + timeout
        while self.frames <= skip:
            if time.monotonic() > deadline:
                raise RuntimeError('No image from the camera. Is Gazebo rendering? Check the output above.')
            self.rclpy.spin_once(self.node, timeout_sec=0.05)
        return self.latest

    def move_camera(self, shot):
        self.move_model(CAMERA_NAME, shot.x, shot.y, shot.z, shot.yaw, shot.pitch)

    def move_model(self, name, x, y, z, yaw, pitch, roll=0.0):
        """Move a model in the running world, turned by yaw and tilted down by pitch (and rolled by roll)."""
        qx, qy, qz, qw = quaternion(yaw, pitch, roll)
        request = (f'name: "{name}" position: {{x: {x} y: {y} z: {z}}} '
                   f'orientation: {{x: {qx} y: {qy} z: {qz} w: {qw}}}')
        result = subprocess.run(
            ['gz', 'service', '-s', f'/world/{WORLD_NAME}/set_pose', '--reqtype', 'gz.msgs.Pose',
             '--reptype', 'gz.msgs.Boolean', '--timeout', str(POSE_TIMEOUT_MS), '--req', request],
            env=self.env, capture_output=True, text=True)
        if 'data: true' not in result.stdout:
            raise RuntimeError(f'Could not move {name}: {result.stdout} {result.stderr}')

    def world(self, world_path):
        engine = ['--render-engine', self.render_engine] if self.render_engine else []
        # Its own process group, so stop() also ends the simulation server that `gz sim` starts. Otherwise a
        # server can outlive it (often after a crash on shutdown) and keep publishing the old world's camera.
        gazebo = subprocess.Popen(['gz', 'sim', '-s', '-r'] + engine + [str(world_path)], env=self.env,
                                  start_new_session=True)
        gazebo.own_group = True
        return gazebo

    def close(self):
        stop(self.bridge)
        self.node.destroy_node()
        self.rclpy.shutdown()


def stop(process):
    """End a process, and every process in its group if it was started leading one (Gazebo, see Capture.world).

    The group is ended even when its leader has already exited, as the server it started may still be running.
    """
    group = getattr(process, 'own_group', False)

    def signal_all(sig):
        try:
            if group:
                os.killpg(process.pid, sig)
            elif process.poll() is None:
                process.send_signal(sig)
        except ProcessLookupError:
            pass

    signal_all(signal.SIGTERM)
    try:
        process.wait(timeout=8)
    except subprocess.TimeoutExpired:
        pass
    if group:
        # The leader may have exited while the server it started is still shutting down, or stuck in a crash.
        deadline = time.monotonic() + 8
        while time.monotonic() < deadline and group_alive(process.pid):
            time.sleep(0.2)
    signal_all(signal.SIGKILL)
    process.wait()
    deadline = time.monotonic() + 5
    while group and time.monotonic() < deadline and group_alive(process.pid):
        time.sleep(0.05)  # killed processes can take a moment to go, and the next world must not meet them
    if group and group_alive(process.pid):
        raise RuntimeError(f'Gazebo (process group {process.pid}) would not stop. End it with: pkill -f "gz sim"')


def group_alive(pgid):
    try:
        os.killpg(pgid, 0)
        return True
    except ProcessLookupError:
        return False
    except PermissionError:
        return True


def capture_world(capture, seed, world, shots, camera, used_seeds_path, split, mode, output):
    """Run Gazebo on the world and save every planned shot. Returns how many of each class were saved."""
    saved = {}
    with tempfile.TemporaryDirectory(prefix='capture-dataset-') as folder:
        world_path = Path(folder) / 'world.sdf'
        world.getroot().find('world').append(camera_model(camera))
        world.write(world_path, encoding='unicode')
        capture.drain()
        gazebo = capture.world(world_path)
        try:
            capture.next_frame(timeout=LOAD_TIMEOUT)  # the world has loaded once the camera is producing images
            # Recorded before the first image is written, so a seed is never reused even after a crash.
            with open(used_seeds_path, 'a', encoding='utf-8') as f:
                f.write(f'{seed}\n')
            for n, shot in enumerate(shots):
                capture.move_camera(shot)
                image = capture.next_frame(skip=SETTLE_FRAMES)
                if image.encoding != 'rgb8':
                    raise RuntimeError(f'Expected rgb8 images but got {image.encoding}')
                folder_path = output / split / mode / shot.label.replace(' ', '_')
                folder_path.mkdir(parents=True, exist_ok=True)
                path = folder_path / f'seed{seed:06d}_room{shot.room}_{n:03d}.png'
                write_png(path, image.width, image.height, image.step, image.data)
                record = {
                    'image': str(path.relative_to(output / split)),
                    'label': shot.label,
                    'seed': seed,
                    'generator_version': gw.GENERATOR_VERSION,
                    'room': shot.room,
                    'room_type': shot.room_type,
                    'search_targets_in_room': shot.search_targets,
                    'subject': shot.target_name,  # the room or model's name in the world
                    'position': shot.position,
                    'camera': {'x': round(shot.x, 3), 'y': round(shot.y, 3), 'z': round(shot.z, 3),
                               'yaw': round(shot.yaw, 4), 'pitch': round(shot.pitch, 4),
                               'fov': round(camera.fov, 4), 'width': camera.width, 'height': camera.height},
                }
                with open(output / split / 'metadata.jsonl', 'a', encoding='utf-8') as f:
                    f.write(json.dumps(record) + '\n')
                saved[shot.label] = saved.get(shot.label, 0) + 1
        finally:
            stop(gazebo)
    return saved


def model_names():
    names = {gw.TARGET.name}
    for items in CATALOGUE.values():
        for item in items:
            names.update(model.name for model in (item.model,) + item.alternatives)
    return sorted(names)


def match_names(given, known, parser, what):
    """Match names ignoring case and treating spaces and underscores alike."""
    simple = {name.lower().replace(' ', '_'): name for name in known}
    chosen = []
    for name in given:
        key = name.lower().replace(' ', '_')
        if key not in simple:
            parser.error(f'unknown {what} "{name}". Choose from: {", ".join(known)}')
        chosen.append(simple[key])
    return chosen


def value_or_range(values, parser, flag):
    if len(values) > 2:
        parser.error(f'{flag} takes one value, or two for a random range')
    return (values[0], values[-1]) if values[0] <= values[-1] else (values[-1], values[0])


def parse_arguments():
    shared = argparse.ArgumentParser(add_help=False)
    shared.add_argument('--output', type=Path, default=ROOT / 'dataset')
    shared.add_argument('--used-seeds', type=Path, default=USED_SEEDS_FILE)
    shared.add_argument('--detail', choices=gw.DETAIL_LEVELS, default=gw.Settings().detail,
                        help='how dressed the rooms are; props only appear at full')
    shared.add_argument('--render-engine', help='Gazebo render engine, such as ogre (default: Gazebo picks, ogre2)')
    shared.add_argument('--plan-only', action='store_true',
                        help='work out the shots and print a summary, without Gazebo or recording any seeds')

    common = argparse.ArgumentParser(add_help=False, parents=[shared])
    common.add_argument('--count', type=int, required=True, help='images to take of each object or room type')
    common.add_argument('--split', choices=SPLITS, default='train',
                        help=f'train uses seeds below {VAL_SEED_START}, val up to {TEST_SEED_START - 1}, '
                             'test the rest')
    common.add_argument('--scan', type=int, default=SCAN_SEEDS,
                        help='unused seeds to plan before capturing, so the most useful worlds are opened first')
    common.add_argument('--per-target', type=int, default=3,
                        help='images of each individual object or room before moving on')
    common.add_argument('--image-size', type=int, nargs=2, default=DEFAULT_IMAGE_SIZE, metavar=('WIDTH', 'HEIGHT'))
    common.add_argument('--fov', type=float, default=DEFAULT_FOV, help='horizontal field of view (degrees)')
    common.add_argument('--pitch', type=float, nargs='+', metavar='DEGREES',
                        help='angle below flat, or two values for a random range. Default: objects are aimed at '
                             f'directly, rooms use {DEFAULT_PITCH:.0f}')
    common.add_argument('--camera-height', type=float, nargs='+', default=list(DEFAULT_HEIGHTS), metavar='METRES',
                        help='height above the floor, or two values for a random range')
    common.add_argument('--target-difficulty', choices=gw.TARGET_DIFFICULTIES, default=gw.Settings().target_difficulty,
                        help='how hidden the search targets are')

    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    modes = parser.add_subparsers(dest='mode', required=True)
    objects = modes.add_parser('objects', parents=[common], help='images of furniture')
    objects.add_argument('--assets', nargs='+', metavar='MODEL', help='model names; default is all of them')
    rooms = modes.add_parser('rooms', parents=[common], help='images of rooms')
    rooms.add_argument('--types', nargs='+', metavar='TYPE', help='room types; default is all of them')
    targets = modes.add_parser('targets', parents=[shared], help='a YOLO dataset of the search targets, '
                               'from drone camera views', formatter_class=argparse.RawDescriptionHelpFormatter,
                               description=tm.__doc__)
    tm.add_arguments(targets)
    args = parser.parse_args()
    if args.mode == 'targets':
        tm.check_arguments(args, parser)
        return args, parser

    if args.mode == 'objects':
        known = model_names()
        args.classes = match_names(args.assets, known, parser, 'asset') if args.assets else known
    else:
        known = sorted(CATALOGUE)
        args.classes = match_names(args.types, known, parser, 'room type') if args.types else known
    heights = value_or_range(args.camera_height, parser, '--camera-height')
    if heights[0] <= 0 or heights[1] >= gw.WALL_HEIGHT:
        parser.error(f'--camera-height must be above 0 and below the {gw.WALL_HEIGHT} m walls')
    pitch = None
    if args.pitch:
        pitch = tuple(math.radians(v) for v in value_or_range(args.pitch, parser, '--pitch'))
    if not 0 < args.fov < 180:
        parser.error('--fov must be between 0 and 180 degrees')
    if args.count < 1 or args.per_target < 1 or args.scan < 1:
        parser.error('--count, --per-target and --scan must be at least 1')
    args.camera = Camera(args.image_size[0], args.image_size[1], math.radians(args.fov), pitch, heights)
    return args, parser


class SeedPlanner:
    """Plans unused seeds in advance and hands out the one that covers the most of what is still needed.

    Planning a world takes milliseconds, but opening it in Gazebo takes much longer, so it pays to open the
    best worlds first instead of seeds in order. Seeds that are planned but not chosen stay unused.
    Classes found at most once per world on average are rare: each of their objects may get TOP_UP images
    instead of per_target, so the last few images of a rare class don't each need another world.
    """

    def __init__(self, args, settings, used):
        self.args, self.settings, self.used = args, settings, used
        self.seeds = (seed for seed in seeds_for_split(args.split) if seed not in used)
        self.plans = {}  # seed -> {class: [images available of each object, up to TOP_UP]}
        self.objects = {label: 0 for label in args.classes}
        self.scanned = 0
        self.caps = {}

    def world(self, seed):
        try:
            world = gw.generate(seed, self.settings)
            gw.validate(*(world[i] for i in (0, 1, 3)))
            return world
        except ValueError:
            return None  # this seed cannot make a valid world

    def scan(self):
        """Plan the next batch of unused seeds. False if there are none left."""
        print(f'Planning up to {self.args.scan} unused seeds to choose from...', flush=True)
        found = False
        for seed in itertools.islice(self.seeds, self.args.scan):
            found = True
            world = self.world(seed)
            if world is None:
                continue
            self.scanned += 1
            rooms, types, _, _, furniture, targets, *_ = world
            everything = {label: 10 ** 9 for label in self.args.classes}
            per_object = {}
            for shot in plan_shots(seed, rooms, types, furniture, targets, self.args.mode, everything,
                                   max(TOP_UP, self.args.per_target), self.args.camera):
                per_object.setdefault(shot.label, {}).setdefault(shot.target_name, 0)
                per_object[shot.label][shot.target_name] += 1
            self.plans[seed] = {label: list(counts.values()) for label, counts in per_object.items()}
            for label, counts in self.plans[seed].items():
                self.objects[label] += len(counts)
        rare = [label for label, n in self.objects.items() if n <= self.scanned]
        self.caps = {label: TOP_UP if label in rare else self.args.per_target for label in self.args.classes}
        if rare and self.args.per_target < TOP_UP:
            print(f'Rare classes, up to {TOP_UP} images of each object: {", ".join(sorted(rare))}', flush=True)
        return found

    def gain(self, seed, needed):
        return sum(min(sum(min(n, self.caps[label]) for n in counts), needed[label])
                   for label, counts in self.plans[seed].items())

    def best(self, needed):
        """The planned seed that covers most of needed, as (seed, world), scanning more seeds if none helps."""
        for _ in range(MAX_SCAN_BATCHES):
            if self.plans:
                seed = max(self.plans, key=lambda s: (self.gain(s, needed), -s))
                if self.gain(seed, needed) > 0:
                    del self.plans[seed]
                    return seed, self.world(seed)
            if not self.scan():
                raise RuntimeError(f'Ran out of {self.args.split} seeds.')
        raise RuntimeError(f'No planned world has a valid shot for: {[k for k, v in needed.items() if v]}. '
                           'Check the camera settings, --detail and --target-difficulty.')


def main():
    args, parser = parse_arguments()
    if not args.plan_only and (not shutil.which('gz') or not shutil.which('ros2')):
        parser.error('Run in Ubuntu with Gazebo installed and ROS 2 Jazzy sourced, or use --plan-only.')
    if args.mode == 'targets':
        tm.run(args)
        return

    settings = gw.Settings(detail=args.detail, target_difficulty=args.target_difficulty)
    needed = {label: args.count for label in args.classes}
    planner = SeedPlanner(args, settings, read_used_seeds(args.used_seeds))
    capture = None
    if not args.plan_only:
        env = os.environ.copy()
        env['GZ_PARTITION'] = f'capture_dataset_{os.getpid()}'
        capture = Capture(env, args.render_engine)
    worlds = 0
    try:
        while any(needed.values()):
            seed, (rooms, types, walls, doors, furniture, targets, spawns, decor, _) = planner.best(needed)
            shots = plan_shots(seed, rooms, types, furniture, targets, args.mode, needed, planner.caps, args.camera)
            if not shots:
                continue
            worlds += 1
            if args.plan_only:
                saved = {}
                for shot in shots:
                    saved[shot.label] = saved.get(shot.label, 0) + 1
            else:
                world = gw.build_sdf(rooms, types, walls, doors, furniture, targets, spawns, decor, settings,
                                     WORLD_NAME)
                saved = capture_world(capture, seed, world, shots, args.camera, args.used_seeds, args.split,
                                      args.mode, args.output)
            for label, number in saved.items():
                needed[label] -= number
            left = sum(needed.values())
            print(f'Seed {seed}: {sum(saved.values())} images, {left} still to take.', flush=True)
    finally:
        if capture:
            capture.close()
    done = 'Would use' if args.plan_only else 'Used'
    print(f'{done} {worlds} worlds for {len(args.classes)} classes, {args.count} images each.')


if __name__ == '__main__':
    main()
