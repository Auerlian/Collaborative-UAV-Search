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
import json
import math
import os
from pathlib import Path
import random
import tempfile
import time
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
SHORT_REPORT_EVERY = 10  # worlds between lists of the bins still short


def log(message=''):
    """Print a line with the time, straight away (the control panel shows output as it comes)."""
    print(f'[{time.strftime("%H:%M:%S")}] {message}' if message else '', flush=True)


def duration(seconds):
    seconds = int(seconds)
    if seconds < 60:
        return f'{seconds}s'
    if seconds < 3600:
        return f'{seconds // 60}m{seconds % 60:02d}s'
    return f'{seconds // 3600}h{seconds % 3600 // 60:02d}m'


def percent_done(all_quotas, splits):
    """How far through the splits being made this run, as '37%'. Images past a split's total don't count."""
    have = wanted = 0
    for split in splits:
        q = all_quotas.get(split)
        if q:
            total = q.positive_total + q.negative_total
            have += min(q.positives, q.positive_total) + min(q.negatives, q.negative_total)
            wanted += total
    return f'{100 * have / wanted:.0f}%' if wanted else '100%'


def short_tags(tags):
    """Tags without their category names, for log lines: 'front, far, wall'."""
    return ', '.join(t.split(':', 1)[1] for t in tags) or 'no tags'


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
    start = time.monotonic()
    try:
        world = gw.generate(seed, settings)
        gw.validate(*(world[i] for i in (0, 1, 3)))
    except ValueError as e:
        log(f'  Planned seed {seed}: no valid world ({e}), skipped.')
        return None
    rooms_used = [room for room, _ in world[5]]
    scene = tv.Scene.build(seed, world, difficulty, any(rooms_used.count(r) > 1 for r in rooms_used))
    scene.world, scene.settings = world, settings
    views = tv.candidate_views(scene, args.camera, args.settings)
    positives = sum(v.kind == 'positive' for v in views)
    log(f'  Planned seed {seed} ({difficulty}{", grouped" if scene.grouped else ""}): {len(scene.rooms)} rooms, '
        f'{len(scene.targets)} targets, {len(views)} possible views ({positives} with a target) '
        f'in {time.monotonic() - start:.1f}s')
    return scene, views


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
    x, y, z, yaw, pitch = tv.target_pose(p)
    return round(x, 3), round(y, 3), round(z, 3), round(yaw, 4), round(pitch, 4)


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
        x, y, z, yaw, pitch = tv.target_pose(p)
        entry = {'name': f'target_{k}', 'room': room, 'room_type': scene.types[room],
                 'x': round(x, 3), 'y': round(y, 3), 'z': round(z, 3), 'yaw': round(yaw, 4), 'pitch': round(pitch, 4),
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
    saved = dropped = 0
    with tempfile.TemporaryDirectory(prefix='capture-targets-') as folder:
        world_path = Path(folder) / 'world.sdf'
        tree = gw.build_sdf(rooms, types, walls, doors, furniture, targets, spawns, decor, scene.settings, cd.WORLD_NAME)
        tree.getroot().find('world').append(cd.camera_model(cam))
        tree.write(world_path, encoding='unicode')
        capture.drain()
        first = not getattr(capture, 'has_loaded', False)
        log(f'  Starting Gazebo for seed {scene.seed}'
            + (' (the first world may download furniture from Fuel, which can take a few minutes)...' if first else '...'))
        start = time.monotonic()
        gazebo = capture.world(world_path)
        try:
            capture.next_frame(timeout=cd.LOAD_TIMEOUT)
            capture.has_loaded = True
            log(f'  Gazebo is rendering after {time.monotonic() - start:.1f}s. Taking {len(views)} views.')
            with open(args.used_seeds, 'a', encoding='utf-8') as f:
                f.write(f'{scene.seed}\n')  # before any image is saved, so a seed is never reused even after a crash
            for n, view in enumerate(views):
                view_start = time.monotonic()
                where = f'  [{n + 1}/{len(views)}]'
                capture.move_camera(SimpleNamespace(x=view.camera[0], y=view.camera[1], z=view.camera[2],
                                                    yaw=view.yaw, pitch=view.pitch))
                image = capture.next_frame(skip=cd.SETTLE_FRAMES)
                if image.encoding != 'rgb8':
                    raise RuntimeError(f'Expected rgb8 images but got {image.encoding}')
                full = bytes(image.data)
                unclear = False
                notes = []
                for t in view.targets:
                    if t.outline is None:
                        continue
                    x, y, z, yaw, pitch = rounded_pose(scene.targets[t.index][1])
                    capture.move_model(f'target_{t.index}', x, y, HIDE_Z, yaw, pitch)
                    without = bytes(capture.next_frame(skip=cd.SETTLE_FRAMES).data)
                    capture.move_model(f'target_{t.index}', x, y, z, yaw, pitch)
                    t.box, t.pixels = changed_box(full, without, image.step, t.outline, cam)
                    t.labelled = (t.box is not None and t.pixels >= MIN_PIXELS
                                  and max(t.box[2] - t.box[0], t.box[3] - t.box[1]) >= args.min_box)
                    if t.labelled:
                        notes.append(f'target_{t.index} {t.pixels} px, box {t.box[2] - t.box[0]}x{t.box[3] - t.box[1]}')
                    elif t.pixels >= NOISE_PIXELS:
                        unclear = True
                        notes.append(f'target_{t.index} only {t.pixels} px'
                                     + (f', box {t.box[2] - t.box[0]}x{t.box[3] - t.box[1]}' if t.box else ''))
                    else:
                        notes.append(f'target_{t.index} hidden')
                if unclear:
                    dropped += 1
                    log(f'{where} {args.progress()} dropped, too little of a target to label clearly: {"; ".join(notes)}')
                    continue
                finish_view(scene, view, args)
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
                what = '; '.join(notes) if view.kind == 'positive' else ('a lookalike, no target' if view.lookalike
                                                                         else 'no target')
                log(f'{where} {args.progress()} saved {name}.png ({what}) [{short_tags(view.tags)}] '
                    f'in {time.monotonic() - view_start:.1f}s')
        finally:
            log('  Stopping Gazebo...')
            cd.stop(gazebo)
    if dropped:
        log(f'  {dropped} of {len(views)} views dropped: a target showed too little to label clearly.')
    return saved


def run_split(cd, capture, args, split, quotas, used, output):
    seeds = (seed for seed in cd.seeds_for_split(split) if seed not in used)
    pool, idle, worlds = {}, 0, 0
    start, at_start = time.monotonic(), quotas.positives + quotas.negatives
    wanted = quotas.positive_total + quotas.negative_total
    while not quotas.done:
        if not pool:
            log(f'Planning {args.pool} worlds to choose from...')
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
            log(f'  Seed {seed}: no view it offers is still needed, skipped ({idle} in a row).')
            if idle > MAX_IDLE_WORLDS:
                raise RuntimeError(f'{idle} worlds in a row had no view still needed. Check the camera settings.')
            continue
        idle = 0
        used.add(seed)
        worlds += 1
        with_targets = sum(v.kind == 'positive' for v in chosen)
        log(f'World {worlds}: seed {seed} ({scene.difficulty}{", grouped" if scene.grouped else ""}), the most useful '
            f'of {len(options)}. {len(chosen)} views: {with_targets} with targets, {len(chosen) - with_targets} without.')
        if args.plan_only:
            for view in chosen:
                quotas.add(view.kind, view.tags)
            saved = len(chosen)
        else:
            saved = capture_world(cd, capture, scene, chosen, args, split, output, quotas)
        have = quotas.positives + quotas.negatives
        elapsed = time.monotonic() - start
        rate = (have - at_start) / elapsed if elapsed > 0 else 0
        left = f', about {duration((wanted - have) / rate)} left' if rate > 0 and have < wanted else ''
        log(f'{args.progress()} done. {split}: {have}/{wanted} images ({quotas.positives}/{quotas.positive_total} with targets, '
            f'{quotas.negatives}/{quotas.negative_total} without) after {worlds} world{"s" if worlds > 1 else ""} and '
            f'{duration(elapsed)}{left}. {"Would take" if args.plan_only else "Saved"} {saved} from seed {seed}.')
        if worlds % SHORT_REPORT_EVERY == 0:
            short = [(f'{c}:{b}', have_, need) for c, b, have_, need in quotas.report() if have_ < need]
            short.sort(key=lambda r: r[1] / r[2])
            if short:
                log('  Furthest behind: ' + ', '.join(f'{tag} {h}/{n}' for tag, h, n in short[:6]))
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


def run(args):
    import capture_dataset as cd  # here, as capture_dataset imports this module
    output = args.output / 'targets'
    used = cd.read_used_seeds(args.used_seeds)
    capture = None
    if not args.plan_only:
        output.mkdir(parents=True, exist_ok=True)
        (output / 'dataset.yaml').write_text(
            '# Written by capture_dataset.py targets. Paths are relative to this file.\n'
            'train: images/train\nval: images/val\ntest: images/test\n'
            f'names:\n  0: {CLASS_NAME}\n', encoding='utf-8')
        env = os.environ.copy()
        env['GZ_PARTITION'] = f'capture_dataset_{os.getpid()}'
        capture = cd.Capture(env, args.render_engine)
    cam = args.camera
    log(f'Target dataset: {args.total} images in all, {"planning only" if args.plan_only else f"saving to {output}"}'
        f'{f", render engine {args.render_engine}" if args.render_engine else ""}.')
    log(f'  Camera: {cam.width}x{cam.height}, {math.degrees(cam.fov):.1f} deg wide, clip {cam.near}-{cam.far} m, '
        f'mount {tuple(round(v, 3) for v in cam.mount)}. Gimbal {math.degrees(cam.pitch[0]):.0f}-'
        f'{math.degrees(cam.pitch[1]):.0f} deg down, drone at {cam.altitude[0]}-{cam.altitude[1]} m.')
    log(f'  Worlds: easy/medium/hard {"/".join(f"{v:g}" for v in args.difficulty_mix)}, group chance '
        f'{args.group_chance:g}, detail {args.detail}, up to {args.per_world} images each, {args.pool} planned ahead. '
        f'{len(used)} seeds already used.')
    all_quotas, worlds = {}, {}
    for split, share in zip(SPLITS, args.split_ratio):  # all first, so the percentage covers every split from the start
        quotas = tv.Quotas(args.total, args.quotas, share)
        records = output / 'metadata' / f'{split}.jsonl'
        if not args.plan_only and records.exists():
            for line in records.read_text(encoding='utf-8').splitlines():
                if line.strip():
                    record = json.loads(line)
                    quotas.add(record['kind'], record['tags'])
        all_quotas[split] = quotas
    making = [split for split, share in zip(SPLITS, args.split_ratio) if split in args.splits and share > 0]
    args.progress = lambda: percent_done(all_quotas, making)
    log(f'  Splits this run: {", ".join(making)}. {args.progress()} done already.')
    try:
        for split, share in zip(SPLITS, args.split_ratio):
            quotas = all_quotas[split]
            if split not in making:
                continue
            if quotas.done:
                log(f'{split}: already complete.')
                continue
            have = quotas.positives + quotas.negatives
            log()
            log(f'{split}: {quotas.positive_total + quotas.negative_total} images wanted ({quotas.positive_total} '
                f'with targets, {quotas.negative_total} without)' + (f', {have} already saved.' if have else '.'))
            worlds[split] = run_split(cd, capture, args, split, quotas, used, output)
            if not args.plan_only:
                write_summary(output, args, all_quotas, worlds)
    finally:
        if capture:
            capture.close()
    for split in args.splits:
        q = all_quotas[split]
        done = 'Would take' if args.plan_only else 'Have'
        print(f'\n{split}: {done} {q.positives + q.negatives} images ({q.positives} with targets, {q.negatives} '
              f'without) from {worlds.get(split, 0)} worlds this run.')
        print(report(q))
