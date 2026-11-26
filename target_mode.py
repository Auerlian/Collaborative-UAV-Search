"""capture_dataset.py targets: a YOLO dataset of the search targets, as a drone's gimbal camera sees them.

The drone hovers at a random height in a free spot, faces any way and tilts its gimbal within its range. Most views
are aimed near a target, which then lands anywhere in the image (sometimes cut off at the edge); others are aimed at
things that look a little like it, or at random, for images with no target. Each world's target difficulty is picked
at random (--difficulty-mix), and some worlds put 2 to 4 targets in one room (--group-chance).

Views are chosen to fill a quota for each category (each --quota is for the whole dataset; categories overlap, so
one image can count towards several). Bounding boxes come from the rendered images: each target that could be in
view is moved away and the view rendered again, and its box is around the pixels that change. So a box covers just
the visible part of the target, using the real furniture meshes, with any render engine. An image is dropped if a
target shows too little to label clearly (fewer than --min-box pixels across).

Output, in <output>/targets/:
  dataset.yaml                      for YOLO training (class 0: target)
  images/<split>/<name>.png
  labels/<split>/<name>.txt         one line per visible target: 0 x_centre y_centre width height (0 to 1); empty if none
  metadata/<split>.jsonl            one line per image: camera and drone pose, every target's 3D pose and box, tags
  summary.json                      images per category against the quotas, for each split

Splits use separate seed ranges, so no world (and no near-identical image) is in two of them. Stopping and
running again carries on where it left off.
"""
import hashlib
import json
import math
import os
from pathlib import Path
import random
import tempfile
from types import SimpleNamespace

import generate_world as gw
import target_views as tv

CLASS_NAME = 'target'
SPLITS = ('train', 'val', 'test')
DEFAULT_SPLIT_RATIO = (0.8, 0.1, 0.1)
DEFAULT_DIFFICULTY_MIX = (0.4, 0.3, 0.3)  # easy, medium, hard
DEFAULT_GROUP_CHANCE = 0.35
DEFAULT_POOL = 6  # worlds planned ahead, so the most useful one is opened next
CHANGE_THRESHOLD = 12  # a pixel has changed if any colour differs by more than this (0 to 255)
NOISE_PIXELS = 3  # fewer changed pixels than this count as none
MIN_PIXELS = 12  # a labelled target shows at least this many pixels
HIDE_Z = -20.0  # m; a target is moved this far below the floor to render a view without it
MAX_IDLE_WORLDS = 200  # give up if this many worlds in a row offer nothing still needed
STALE_FRAMES = 40  # frames to wait for the camera to show a new view before deciding Gazebo is stuck
HIDE_WAIT_FRAMES = 4  # extra frames to wait when hiding a target changes nothing, before accepting it was hidden
MAX_FAILED_LOADS = 3  # stop if this many worlds in a row never show a camera image
MIN_COLOURS = 4  # an image with fewer colours (sampled) is featureless: one plain wall or floor fills the view


def add_arguments(parser):
    group = parser.add_argument_group('dataset')
    group.add_argument('--total', type=int, default=tv.DEFAULT_TOTAL, help='images across all splits')
    group.add_argument('--quota', action='append', default=[], metavar='CATEGORY=N',
                       help='images a category needs across all splits, shared equally by its bins; repeatable. '
                            f'Defaults, for {tv.DEFAULT_TOTAL} images and scaled to --total: '
                            + ', '.join(f'{k}={q}' for k, (_, q) in tv.CATEGORIES.items()))
    group.add_argument('--split-ratio', type=float, nargs=3, default=list(DEFAULT_SPLIT_RATIO),
                       metavar=('TRAIN', 'VAL', 'TEST'))
    group.add_argument('--splits', nargs='+', choices=SPLITS, default=list(SPLITS), help='splits to make this run')
    group.add_argument('--per-world', type=int, default=tv.DEFAULT_PER_WORLD, help='most images from one world')
    group.add_argument('--min-box', type=float, default=tv.DEFAULT_MIN_BOX,
                       help='px; smallest box a visible target may have, along its longest side')
    group.add_argument('--distance-bins', type=float, nargs=2, default=list(tv.DEFAULT_DISTANCE_BINS),
                       metavar=('CLOSE', 'FAR'), help='m; close is below the first, far above the second')
    group.add_argument('--max-distance', type=float, default=tv.DEFAULT_MAX_DISTANCE,
                       help='m; furthest an aimed view is from its target')
    group.add_argument('--pool', type=int, default=DEFAULT_POOL, help='worlds planned ahead to choose from')
    camera = parser.add_argument_group('camera (default: as drone.sdf; --drone-sdf reads them from a file, and the '
                                       'other options override it)')
    camera.add_argument('--drone-sdf', type=Path, help="read the image size, field of view, clip and mount from "
                                                       "this drone's camera sensor")
    camera.add_argument('--camera-sensor', help='the camera sensor to read, if the drone has more than one')
    camera.add_argument('--image-size', type=int, nargs=2, metavar=('WIDTH', 'HEIGHT'))
    camera.add_argument('--fov', type=float, help='horizontal field of view (degrees)')
    camera.add_argument('--clip', type=float, nargs=2, metavar=('NEAR', 'FAR'), help='m')
    camera.add_argument('--camera-mount', type=float, nargs=3, metavar=('X', 'Y', 'Z'),
                        help="m; the camera's position from the drone's centre, x forward")
    camera.add_argument('--gimbal-pitch', type=float, nargs=2, metavar=('MIN', 'MAX'),
                        default=[math.degrees(a) for a in tv.DEFAULT_GIMBAL], help='degrees below flat')
    camera.add_argument('--altitude', type=float, nargs=2, metavar=('MIN', 'MAX'), default=list(tv.DEFAULT_ALTITUDE),
                        help="m; height of the drone's centre above the floor")
    world = parser.add_argument_group('worlds')
    world.add_argument('--difficulty-mix', type=float, nargs=3, default=list(DEFAULT_DIFFICULTY_MIX),
                       metavar=('EASY', 'MEDIUM', 'HARD'), help='how often each target difficulty is used')
    world.add_argument('--group-chance', type=float, default=DEFAULT_GROUP_CHANCE,
                       help='chance that a world has a room with 2 to 4 targets (0 to 1)')


def check_arguments(args, parser):
    values = {}
    if args.drone_sdf:
        try:
            values = tv.read_drone_camera(args.drone_sdf, args.camera_sensor)
        except (OSError, ValueError) as error:
            parser.error(f'--drone-sdf: {error}')
    if args.image_size:
        values['width'], values['height'] = args.image_size
    if args.fov is not None:
        values['fov'] = math.radians(args.fov)
    if args.clip:
        values['near'], values['far'] = args.clip
    if args.camera_mount:
        values['mount'] = tuple(args.camera_mount)
    pitch = tuple(math.radians(v) for v in sorted(args.gimbal_pitch))
    altitude = tuple(sorted(args.altitude))
    args.camera = tv.DroneCamera(**values, pitch=pitch, altitude=altitude)
    cam = args.camera
    if not 0 < cam.fov < math.pi or cam.width < 1 or cam.height < 1 or not 0 < cam.near < cam.far:
        parser.error('the camera needs a field of view between 0 and 180 degrees, a size and 0 < near < far')
    if not -90 < args.gimbal_pitch[0] <= 90 or not -90 <= args.gimbal_pitch[1] <= 90:
        parser.error('--gimbal-pitch must be between -90 and 90 degrees')
    if altitude[0] <= 0 or altitude[1] > gw.WALL_HEIGHT - tv.CEILING_GAP:
        parser.error(f'--altitude must be above 0 and at most {gw.WALL_HEIGHT - tv.CEILING_GAP} m')
    args.quotas = {name: round(quota * args.total / tv.DEFAULT_TOTAL) for name, (_, quota) in tv.CATEGORIES.items()}
    for text in args.quota:
        name, _, number = text.partition('=')
        if name not in args.quotas or not number.isdigit():
            parser.error(f'--quota takes CATEGORY=N, with a category from: {", ".join(args.quotas)}')
        args.quotas[name] = int(number)
    if args.quotas['negative'] > args.total:
        parser.error('the negative quota is more than --total')
    if any(r < 0 for r in args.split_ratio) or sum(args.split_ratio) <= 0:
        parser.error('--split-ratio needs three shares, not all 0')
    args.split_ratio = [r / sum(args.split_ratio) for r in args.split_ratio]
    if any(v < 0 for v in args.difficulty_mix) or sum(args.difficulty_mix) <= 0:
        parser.error('--difficulty-mix needs three weights, not all 0')
    if not 0 <= args.group_chance <= 1:
        parser.error('--group-chance must be between 0 and 1')
    bins = tuple(sorted(args.distance_bins))
    if bins[0] <= 0 or args.max_distance <= bins[1]:
        parser.error('--distance-bins must be above 0 and below --max-distance')
    if args.total < 1 or args.per_world < 1 or args.pool < 1:
        parser.error('--total, --per-world and --pool must be at least 1')
    args.settings = tv.TargetSettings(bins, args.max_distance, args.min_box, args.per_world)


def plan_world(seed, args):
    """(Scene, candidate views) for a seed, or None if it can't make a valid world."""
    difficulty = random.Random(f'{seed}:difficulty').choices(gw.TARGET_DIFFICULTIES, args.difficulty_mix)[0]
    settings = gw.Settings(detail=args.detail, target_difficulty=difficulty, group_chance=args.group_chance)
    try:
        world = gw.generate(seed, settings)
        gw.validate(*(world[i] for i in (0, 1, 3)))
    except ValueError:
        return None
    rooms_used = [room for room, _ in world[5]]
    scene = tv.Scene.build(seed, world, difficulty, any(rooms_used.count(r) > 1 for r in rooms_used))
    scene.world, scene.settings = world, settings
    return scene, tv.candidate_views(scene, args.camera, args.settings)


def changed_box(full, without, step, outline, cam):
    """The box around the pixels inside outline (widened by 2 px) that differ between two images, and their count."""
    x0, y0 = max(int(outline[0]) - 2, 0), max(int(outline[1]) - 2, 0)
    x1, y1 = min(int(math.ceil(outline[2])) + 2, cam.width), min(int(math.ceil(outline[3])) + 2, cam.height)
    count, lo_x, lo_y, hi_x, hi_y = 0, cam.width, cam.height, -1, -1
    for y in range(y0, y1):
        row = y * step
        for x in range(x0, x1):
            i = row + 3 * x
            if (abs(full[i] - without[i]) > CHANGE_THRESHOLD or abs(full[i + 1] - without[i + 1]) > CHANGE_THRESHOLD
                    or abs(full[i + 2] - without[i + 2]) > CHANGE_THRESHOLD):
                count += 1
                lo_x, lo_y, hi_x, hi_y = min(lo_x, x), min(lo_y, y), max(hi_x, x), max(hi_y, y)
    return ((lo_x, lo_y, hi_x + 1, hi_y + 1) if count else None), count


def rounded_pose(p):
    """The target's pose as written in the world file, so putting it back leaves it exactly where it was."""
    x, y, z, yaw, pitch, roll = tv.target_pose(p)
    return round(x, 3), round(y, 3), round(z, 3), round(yaw, 4), round(pitch, 4), round(roll, 4)


def fresh_frame(capture, image, old, frames):
    """Wait up to frames more frames for an image whose SHA-1 is not in old.

    Returns (image, its bytes, frames waited), or with None for frames waited if every frame matched old: then the
    image is the last one received.
    """
    data = bytes(image.data)
    for waited in range(frames + 1):
        if waited:
            image = capture.next_frame()
            data = bytes(image.data)
        if hashlib.sha1(data).digest() not in old:
            return image, data, waited
    return image, data, None


def colours(data, step=3 * 61):
    """How many colours a sample of an rgb8 image's pixels has (every 61st pixel; at most 64)."""
    found = set()
    for i in range(0, len(data) - 2, step):
        found.add(data[i:i + 3])
        if len(found) >= 64:
            break
    return len(found)


def finish_view(scene, view, args):
    """Set a view's kind and tags from its final labels."""
    if view.labelled:
        view.kind = 'positive'
        view.tags = tv.view_tags(scene, view, args.settings)
    else:
        view.kind = 'negative'
        project = tv.projector(view.camera, view.yaw, view.pitch, args.camera)
        view.lookalike = tv.lookalike_in_view(scene, view.camera, project, args.camera)
        view.tags = ['negative:lookalike' if view.lookalike else 'negative:empty']


def record_for(scene, view, args, split, name):
    cam = args.camera
    qx, qy, qz, qw = quaternion(view.yaw, view.pitch)
    seen = {t.index: t for t in view.targets}
    targets = []
    for k, (room, p) in enumerate(scene.targets):
        x, y, z, yaw, pitch, roll = tv.target_pose(p)
        entry = {'name': f'target_{k}', 'room': room, 'room_type': scene.types[room],
                 'x': round(x, 3), 'y': round(y, 3), 'z': round(z, 3), 'yaw': round(yaw, 4), 'pitch': round(pitch, 4),
                 'roll': round(roll, 4),
                 'centre': [round(v, 3) for v in tv.target_centre(p)],
                 'placement': tv.target_placement(p), 'hidden_in': p.on.model.name if p.on else None,
                 'position': tv.position_tags(scene, k), 'in_view': k in seen, 'labelled': False}
        t = seen.get(k)
        if t:
            entry.update(distance=round(t.distance, 3), angle=t.angle, in_frame_share=round(t.in_frame, 3),
                         visible_share=round(t.visible, 3), occluded_share=round(t.occluded, 3),
                         occluders=t.occluders, labelled=t.labelled, pixels=getattr(t, 'pixels', None))
            if t.labelled:
                x0, y0, x1, y1 = t.box
                entry['box'] = [round(v, 1) for v in t.box]
                entry['yolo'] = [round((x0 + x1) / 2 / cam.width, 6), round((y0 + y1) / 2 / cam.height, 6),
                                 round((x1 - x0) / cam.width, 6), round((y1 - y0) / cam.height, 6)]
        targets.append(entry)
    dx, dy, dz, dyaw = view.drone
    return {
        'image': f'images/{split}/{name}.png', 'labels': f'labels/{split}/{name}.txt', 'split': split,
        'seed': scene.seed, 'generator_version': gw.GENERATOR_VERSION, 'render_engine': args.render_engine or 'default',
        'detail': args.detail, 'target_difficulty': scene.difficulty, 'group_chance': args.group_chance,
        'grouped': scene.grouped, 'kind': view.kind, 'tags': view.tags, 'lookalike': view.lookalike,
        'room': view.room, 'room_type': scene.types[view.room] if view.room is not None else None,
        'drone': {'x': round(dx, 3), 'y': round(dy, 3), 'z': round(dz, 3), 'yaw': round(dyaw, 4)},
        'camera': {'x': round(view.camera[0], 3), 'y': round(view.camera[1], 3), 'z': round(view.camera[2], 3),
                   'roll': 0.0, 'pitch': round(view.pitch, 4), 'yaw': round(view.yaw, 4),
                   'quaternion_xyzw': [round(v, 6) for v in (qx, qy, qz, qw)],
                   'width': cam.width, 'height': cam.height, 'fov': round(cam.fov, 5),
                   'fx': round(cam.focal, 3), 'fy': round(cam.focal, 3), 'cx': cam.width / 2, 'cy': cam.height / 2,
                   'near': cam.near, 'far': cam.far, 'mount': list(cam.mount)},
        'targets': targets,
    }


def quaternion(yaw, pitch):
    cy, sy, cp, sp = math.cos(yaw / 2), math.sin(yaw / 2), math.cos(pitch / 2), math.sin(pitch / 2)
    return -sy * sp, cy * sp, sy * cp, cy * cp


def capture_world(cd, capture, scene, views, args, split, output, quotas):
    """Open the world in Gazebo, take the views and save those that label cleanly. Returns how many were saved."""
    cam = args.camera
    rooms, types, walls, doors, furniture, targets, spawns, decor, _ = scene.world
    saved = dropped = surplus = blank = late = 0
    seen = set()  # every image so far in this world: a view showing one of them is a late frame of an old view
    with tempfile.TemporaryDirectory(prefix='capture-targets-') as folder:
        world_path = Path(folder) / 'world.sdf'
        tree = gw.build_sdf(rooms, types, walls, doors, furniture, targets, spawns, decor, scene.settings, cd.WORLD_NAME)
        tree.getroot().find('world').append(cd.camera_model(cam))
        tree.write(world_path, encoding='unicode')
        capture.drain()
        gazebo = capture.world(world_path)
        try:
            try:
                capture.next_frame(timeout=cd.LOAD_TIMEOUT)
            except RuntimeError:
                capture.failed_loads = getattr(capture, 'failed_loads', 0) + 1
                if capture.failed_loads >= MAX_FAILED_LOADS:
                    raise
                with open(args.used_seeds, 'a', encoding='utf-8') as f:
                    f.write(f'{scene.seed}\n')  # so the next pick is another world
                print(f'  Seed {scene.seed}: Gazebo showed no camera image within {cd.LOAD_TIMEOUT:.0f} s, so this '
                      'world is skipped.', flush=True)
                return 0
            capture.failed_loads = 0
            with open(args.used_seeds, 'a', encoding='utf-8') as f:
                f.write(f'{scene.seed}\n')  # before any image is saved, so a seed is never reused even after a crash
            for n, view in enumerate(views):
                capture.move_camera(SimpleNamespace(x=view.camera[0], y=view.camera[1], z=view.camera[2],
                                                    yaw=view.yaw, pitch=view.pitch))
                image = capture.next_frame(skip=cd.SETTLE_FRAMES)
                if image.encoding != 'rgb8':
                    raise RuntimeError(f'Expected rgb8 images but got {image.encoding}')
                old = seen | {getattr(capture, 'last_view', None)}
                plain = colours(bytes(image.data)) < MIN_COLOURS
                # Two views of the same plain wall can match exactly, so for one of those wait only briefly.
                image, full, waited = fresh_frame(capture, image, old, HIDE_WAIT_FRAMES if plain else STALE_FRAMES)
                featureless = colours(full) < MIN_COLOURS
                if waited is None and not featureless:
                    raise RuntimeError(
                        f'The camera image did not change after moving to view {n} of seed {scene.seed}, even '
                        f'after {STALE_FRAMES} more frames, so Gazebo is not showing this world (an old Gazebo '
                        'may still be running). Stop every capture and Gazebo (pkill -f capture_dataset; '
                        'pkill -f "gz sim"), then run it again.')
                late += bool(waited)
                digest = hashlib.sha1(full).digest()
                seen.add(digest)
                capture.last_view = digest
                unclear = False
                for t in view.targets:
                    if t.outline is None:
                        continue
                    x, y, z, yaw, pitch, roll = rounded_pose(scene.targets[t.index][1])
                    capture.move_model(f'target_{t.index}', x, y, HIDE_Z, yaw, pitch, roll)
                    hidden = capture.next_frame(skip=cd.SETTLE_FRAMES)
                    # Unchanged may only mean the frame is late, which would label a visible target as hidden.
                    _, without, _ = fresh_frame(capture, hidden, {hashlib.sha1(full).digest()}, HIDE_WAIT_FRAMES)
                    seen.add(hashlib.sha1(without).digest())
                    capture.move_model(f'target_{t.index}', x, y, z, yaw, pitch, roll)
                    t.box, t.pixels = changed_box(full, without, image.step, t.outline, cam)
                    t.labelled = (t.box is not None and t.pixels >= MIN_PIXELS
                                  and max(t.box[2] - t.box[0], t.box[3] - t.box[1]) >= args.min_box)
                    if t.pixels >= NOISE_PIXELS and not t.labelled:
                        unclear = True
                if unclear:
                    dropped += 1
                    continue
                finish_view(scene, view, args)
                if view.kind == 'negative' and featureless:
                    blank += 1  # a plain wall or floor filling the view teaches nothing
                    continue
                if view.kind == 'negative' and not quotas.score(view):
                    surplus += 1  # aimed at a target that turned out hidden, and no more without one are needed
                    continue
                name = f'seed{scene.seed:06d}_{n:02d}'
                for kind in ('images', 'labels'):
                    (output / kind / split).mkdir(parents=True, exist_ok=True)
                cd.write_png(output / 'images' / split / f'{name}.png', image.width, image.height, image.step, full)
                record = record_for(scene, view, args, split, name)
                lines = [f'0 {" ".join(f"{v:.6f}" for v in t["yolo"])}\n' for t in record['targets'] if t['labelled']]
                (output / 'labels' / split / f'{name}.txt').write_text(''.join(lines), encoding='utf-8')
                (output / 'metadata').mkdir(parents=True, exist_ok=True)
                with open(output / 'metadata' / f'{split}.jsonl', 'a', encoding='utf-8') as f:
                    f.write(json.dumps(record) + '\n')
                quotas.add(view.kind, view.tags)
                saved += 1
        finally:
            cd.stop(gazebo)
    if dropped:
        print(f'  {dropped} image(s) dropped: a target showed too little to label clearly.', flush=True)
    if surplus:
        print(f'  {surplus} image(s) without a target not kept: that quota is full.', flush=True)
    if late:
        print(f'  {late} view(s) waited for a late camera frame.', flush=True)
    if blank:
        print(f'  {blank} image(s) of a plain surface filling the view not kept.', flush=True)
    return saved


def run_split(cd, capture, args, split, quotas, used, output):
    seeds = (seed for seed in cd.seeds_for_split(split) if seed not in used)
    pool, idle, worlds = {}, 0, 0
    while not quotas.done:
        while len(pool) < args.pool:
            seed = next(seeds, None)
            if seed is None:
                break
            plan = plan_world(seed, args)
            if plan:
                pool[seed] = plan
        if not pool:
            raise RuntimeError(f'Ran out of {split} seeds.')
        options = {seed: quotas.choose(views, args.per_world) for seed, (_, views) in pool.items()}
        seed = max(options, key=lambda s: (options[s][1], -s))
        scene, _ = pool.pop(seed)
        chosen = options[seed][0]
        if not chosen:
            idle += 1
            if idle > MAX_IDLE_WORLDS:
                raise RuntimeError(f'{idle} worlds in a row had no view still needed. Check the camera settings.')
            continue
        idle = 0
        used.add(seed)
        worlds += 1
        if args.plan_only:
            for view in chosen:
                quotas.add(view.kind, view.tags)
            saved = len(chosen)
        else:
            saved = capture_world(cd, capture, scene, chosen, args, split, output, quotas)
        print(f'{split} seed {seed} ({scene.difficulty}{", grouped" if scene.grouped else ""}): {saved} images. '
              f'{quotas.positives}/{quotas.positive_total} with targets, '
              f'{quotas.negatives}/{quotas.negative_total} without.', flush=True)
    return worlds


def report(quotas):
    lines, category = [], None
    for name, b, have, need in quotas.report():
        if name != category:
            lines.append(f'  {name}')
            category = name
        mark = '' if have >= need else '  (short)'
        lines.append(f'    {b:<12} {have:>5} / {need}{mark}')
    return '\n'.join(lines)


def write_summary(output, args, all_quotas, worlds):
    summary = {'total_wanted': args.total, 'quotas': args.quotas, 'split_ratio': args.split_ratio, 'splits': {}}
    for split, quotas in all_quotas.items():
        summary['splits'][split] = {
            'images': quotas.positives + quotas.negatives, 'with_targets': quotas.positives,
            'without_targets': quotas.negatives, 'wanted': quotas.total, 'worlds_this_run': worlds.get(split, 0),
            'categories': {f'{c}:{b}': {'have': have, 'quota': need} for c, b, have, need in quotas.report()},
        }
    (output / 'summary.json').write_text(json.dumps(summary, indent=2) + '\n', encoding='utf-8')


def claim_output(output):
    """Stop two captures writing to one dataset: they would pick the same seeds and overwrite each other's images.

    A file holding this machine's name and process id, removed when the run ends. One left by a crash is taken over.
    """
    lock = output / 'capture.pid'
    host = os.uname().nodename
    if lock.exists():
        try:
            other_host, other_pid = lock.read_text(encoding='utf-8').split()
            other_pid = int(other_pid)
        except ValueError:
            other_host = None  # unreadable, so treat it as left over
        if other_host is not None and other_host != host:
            raise SystemExit(f'A capture on {other_host} (process {other_pid}) is writing to {output}. If it is '
                             f'no longer running, delete {lock} and run again.')
        if other_host == host and process_running(other_pid):
            raise SystemExit(f'Another capture (process {other_pid}) is already writing to {output}. Stop it '
                             f'first (pkill -f capture_dataset) or wait for it to finish. If none is running, '
                             f'delete {lock}.')
    lock.write_text(f'{host} {os.getpid()}\n', encoding='utf-8')
    return lock


def process_running(pid):
    try:
        os.kill(pid, 0)
        return True
    except ProcessLookupError:
        return False
    except PermissionError:
        return True


def run(args):
    import capture_dataset as cd  # here, as capture_dataset imports this module
    output = args.output / 'targets'
    used = cd.read_used_seeds(args.used_seeds)
    capture = None
    if not args.plan_only:
        output.mkdir(parents=True, exist_ok=True)
        lock = claim_output(output)
        (output / 'dataset.yaml').write_text(
            '# Written by capture_dataset.py targets. Paths are relative to this file.\n'
            'train: images/train\nval: images/val\ntest: images/test\n'
            f'names:\n  0: {CLASS_NAME}\n', encoding='utf-8')
        env = os.environ.copy()
        env['GZ_PARTITION'] = f'capture_dataset_{os.getpid()}'
        capture = cd.Capture(env, args.render_engine)
    all_quotas, worlds = {}, {}
    try:
        for split, share in zip(SPLITS, args.split_ratio):
            quotas = tv.Quotas(args.total, args.quotas, share)
            records = output / 'metadata' / f'{split}.jsonl'
            if not args.plan_only and records.exists():
                for line in records.read_text(encoding='utf-8').splitlines():
                    if line.strip():
                        record = json.loads(line)
                        quotas.add(record['kind'], record['tags'])
            all_quotas[split] = quotas
            if split not in args.splits or share == 0:
                continue
            if quotas.done:
                print(f'{split}: already complete.')
                continue
            worlds[split] = run_split(cd, capture, args, split, quotas, used, output)
            if not args.plan_only:
                write_summary(output, args, all_quotas, worlds)
    finally:
        if capture:
            capture.close()
        if not args.plan_only:
            lock.unlink(missing_ok=True)
    for split in args.splits:
        q = all_quotas[split]
        done = 'Would take' if args.plan_only else 'Have'
        print(f'\n{split}: {done} {q.positives + q.negatives} images ({q.positives} with targets, {q.negatives} '
              f'without) from {worlds.get(split, 0)} worlds this run.')
        print(report(q))
