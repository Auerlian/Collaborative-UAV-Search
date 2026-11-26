#!/usr/bin/env python3
"""Place search targets by hand in a piece of furniture, for hard mode's hiding spots.

  python3 hiding_spot_editor.py --list            the furniture models and how many spots each has
  python3 hiding_spot_editor.py Sofa              open Gazebo with a sofa and targets to place

Gazebo opens, paused, with the furniture at the origin, any spots it already has filled with targets, and a few
spare targets parked beside it. Select a target and use Gazebo's Translate (T) and Rotate (R) tools, or type its
pose in the Component Inspector, to put it somewhere well hidden. A small window lists the targets: Read positions
picks up where they are now (a target moved from its parking place is ticked to keep), and Save writes every
ticked target to hiding_spots.json as a spot in the furniture's own frame, replacing that model's earlier list.
Untick a target to delete its spot.

Each spot also has a view rule and a jitter. Jitter moves the target a little at random each time a world uses
the spot (±xy cm along x and y, ±yaw degrees about the vertical), so it is not always in exactly the same place.
The view rule says where the dataset planner may expect to see it from: 'open' leaves it to the rendered images,
'above' only from above the furniture's top, 'front' only from its front. Labels always come from the rendered
images, so the rule only steers which views are planned.

generate_world.py reads hiding_spots.json when it starts: hard mode then picks among the measured spots and these.
Tick "Replace measured spots" to use only the placed ones for that model.
"""
import argparse
import json
import math
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile
import time
import xml.etree.ElementTree as ET

import generate_world as gw

WORLD_NAME = 'hiding_spot_editor'
PARKED = 3  # spare targets beside the furniture when the editor opens
PARK_GAP = 0.35  # m between parked targets, and from the furniture
MOVED = 0.01  # m; a parked target further than this from its parking place has been moved
DEFAULT_JITTER_XY = 0.02  # m
DEFAULT_JITTER_YAW = 10.0  # degrees
POSE_TIMEOUT_S = 8.0
SERVICE_TIMEOUT_MS = 5000
ABOUT = ('Hiding spots placed with hiding_spot_editor.py. Each pose is the target model origin (x, y, z in m; roll, '
         'pitch, yaw in radians) in the furniture model\'s own frame. See WORLD_CONSTRAINTS.md.')


# ---- Spots file ----

def read_file(path):
    """The whole spots file as a dict, or an empty one."""
    path = Path(path)
    return json.loads(path.read_text(encoding='utf-8')) if path.is_file() else {}


def write_file(path, data):
    data = dict(data)
    data['_about'] = ABOUT
    ordered = {'_about': ABOUT, **{k: data[k] for k in sorted(data) if not k.startswith('_')}}
    text = json.dumps(ordered, indent=2)
    text = re.sub(r'\[\s+([-\d.,\s]+?)\s+\]', lambda m: '[' + ', '.join(v.strip() for v in m.group(1).split(',')) + ']',
                  text)  # each pose on one line
    Path(path).write_text(text + '\n', encoding='utf-8')


def spot_entry(pose, view='open', jitter_xy=DEFAULT_JITTER_XY, jitter_yaw_deg=DEFAULT_JITTER_YAW, jitter_z=0.0,
               note=''):
    return {'pose': [round(v, 4) for v in pose], 'view': view, 'jitter_xy': round(jitter_xy, 4),
            'jitter_yaw_deg': round(jitter_yaw_deg, 2), 'jitter_z': round(jitter_z, 4), 'note': note}


def save_spots(path, model_name, spots, replace_measured):
    """Make spots (spot_entry dicts) the whole list for one model, keeping every other model's."""
    data = read_file(path)
    if spots or replace_measured:
        data[model_name] = {'replace_measured': bool(replace_measured), 'spots': spots}
    else:
        data.pop(model_name, None)
    write_file(path, data)
    gw.read_hiding_spots(path)  # the generator must be able to read what was written


# ---- Poses ----

def quaternion_to_rpy(qx, qy, qz, qw):
    roll = math.atan2(2 * (qw * qx + qy * qz), 1 - 2 * (qx * qx + qy * qy))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (qw * qy - qz * qx))))
    yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
    return roll, pitch, yaw


def parse_pose_info(text):
    """{name: (x, y, z, roll, pitch, yaw)} from `gz topic -e` output of a Pose_V message (zero fields are left out)."""
    poses, stack, current = {}, [], None
    for raw in text.splitlines():
        line = raw.strip()
        if line.endswith('{'):
            block = line[:-1].strip()
            stack.append(block)
            if stack == ['pose']:
                current = {'name': None, 'position': {}, 'orientation': {}}
            continue
        if line == '}':
            if stack == ['pose'] and current and current['name']:
                p, o = current['position'], current['orientation']
                rpy = quaternion_to_rpy(o.get('x', 0.0), o.get('y', 0.0), o.get('z', 0.0), o.get('w', 1.0))
                poses[current['name']] = (p.get('x', 0.0), p.get('y', 0.0), p.get('z', 0.0)) + rpy
            if stack:
                stack.pop()
            continue
        if ':' not in line or current is None or not stack or stack[0] != 'pose':
            continue
        key, value = (part.strip() for part in line.split(':', 1))
        if len(stack) == 1 and key == 'name':
            current['name'] = value.strip('"')
        elif len(stack) == 2 and stack[1] in ('position', 'orientation') and key in 'xyzw':
            current[stack[1]][key] = float(value)
    return poses


def to_host_frame(host, target):
    """A target's world pose (x, y, z, roll, pitch, yaw) in the frame of a host that is only turned about z."""
    hx, hy, hz, _, _, hyaw = host
    x, y, z, roll, pitch, yaw = target
    c, s = math.cos(-hyaw), math.sin(-hyaw)
    dx, dy = x - hx, y - hy
    yaw = (yaw - hyaw + math.pi) % (2 * math.pi) - math.pi
    return c * dx - s * dy, s * dx + c * dy, z - hz, roll, pitch, yaw


def host_origin(model):
    """Where the furniture's model origin is in the editor world: at (0, 0), resting on the floor."""
    return 0.0, 0.0, -model.base, 0.0, 0.0, 0.0


def host_rect(model):
    w, d, _ = model.size
    cx, cy = model.centre
    return cx - w / 2, cy - d / 2, cx + w / 2, cy + d / 2


def parking(model, k):
    """Where spare target k waits: in a row in front of the furniture (its -y side), standing on the floor."""
    rect = host_rect(model)
    x = rect[0] + PARK_GAP / 2 + k * PARK_GAP
    y = rect[1] - PARK_GAP
    return x, y, -gw.TARGET.base, 0.0, 0.0, -math.pi / 2


# ---- World ----

def build_world(model, spots, parked):
    """The editor's SDF tree: floor, light, the furniture at the origin, a target per spot, then parked ones.

    Returns (tree, names), where names[k] is the model name of row k (spots first, then parked targets).
    """
    sdf = ET.Element('sdf', version='1.9')
    world = gw.sub(sdf, 'world', name=WORLD_NAME)
    gw.sub(world, 'plugin', filename='gz-sim-physics-system', name='gz::sim::systems::Physics')
    gw.sub(world, 'plugin', filename='gz-sim-scene-broadcaster-system', name='gz::sim::systems::SceneBroadcaster')
    gw.sub(world, 'plugin', filename='gz-sim-user-commands-system', name='gz::sim::systems::UserCommands')
    scene = gw.sub(world, 'scene')
    gw.sub(scene, 'ambient', '0.5 0.5 0.5 1')
    gw.sub(scene, 'background', '0.8 0.85 0.9 1')
    light = gw.sub(world, 'light', name='sun', type='directional')
    gw.sub(light, 'pose', '0 0 8 0 0 0')
    gw.sub(light, 'direction', '-0.4 0.2 -0.9')
    gw.sub(light, 'diffuse', '0.9 0.9 0.9 1')
    gw.sub(light, 'cast_shadows', 'true')
    floor = gw.sub(world, 'model', name='floor')
    gw.sub(floor, 'static', 'true')
    link = gw.sub(floor, 'link', name='link')
    for kind in ('collision', 'visual'):
        element = gw.sub(link, kind, name=kind)
        gw.sub(element, 'pose', '0 0 -0.05 0 0 0')
        gw.sub(gw.sub(gw.sub(element, 'geometry'), 'box'), 'size', '8 8 0.1')
        if kind == 'visual':
            material = gw.sub(element, 'material')
            gw.sub(material, 'ambient', gw.FLOOR_COLOUR)
            gw.sub(material, 'diffuse', gw.FLOOR_COLOUR)
    gw.placed_model(world, 'host', gw.Placed(model, 0.0, 0.0, 0.0, host_rect(model), 0.0))
    names = []
    for k, spot in enumerate(spots):
        x, y, z, roll, pitch, yaw = spot['pose']
        hx, hy, hz, *_ = host_origin(model)
        names.append(f'target_{k}')
        gw.placed_model(world, names[-1], gw.target_at(hx + x, hy + y, hz + z, roll, pitch, yaw))
    for k in range(parked):
        names.append(f'target_{len(names)}')
        gw.placed_model(world, names[-1], gw.target_at(*parking(model, k)))
    return ET.ElementTree(sdf), names


def target_sdf(name, pose):
    """A standalone model file for one target, for spawning a new one into the running world."""
    sdf = ET.Element('sdf', version='1.9')
    holder = ET.Element('world')
    gw.placed_model(holder, name, gw.target_at(*pose))
    sdf.append(holder.find('model'))
    return ET.ElementTree(sdf)


# ---- Gazebo ----

class Session:
    """A Gazebo world of its own (its own GZ_PARTITION), and the commands the editor sends it."""

    def __init__(self, world_path, gui=True, render_engine=None):
        self.env = os.environ.copy()
        self.env['GZ_PARTITION'] = f'hiding_spot_editor_{os.getpid()}'
        command = ['gz', 'sim'] + ([] if gui else ['-s'])
        if render_engine:
            command += ['--render-engine', render_engine]
        self.process = subprocess.Popen(command + [str(world_path)], env=self.env)

    def poses(self, timeout=POSE_TIMEOUT_S):
        """{model name: (x, y, z, roll, pitch, yaw)} for every model, as the simulation has them now."""
        try:
            result = subprocess.run(['gz', 'topic', '-e', '-n', '1', '-t', f'/world/{WORLD_NAME}/pose/info'],
                                    env=self.env, capture_output=True, text=True, timeout=timeout)
        except subprocess.TimeoutExpired:
            raise RuntimeError('Gazebo sent no poses. Is the world still loading?') from None
        poses = parse_pose_info(result.stdout)
        if 'host' not in poses:
            raise RuntimeError('Gazebo sent no poses for the furniture yet. Wait for the world to load.')
        return poses

    def service(self, name, reqtype, request):
        result = subprocess.run(
            ['gz', 'service', '-s', f'/world/{WORLD_NAME}/{name}', '--reqtype', reqtype, '--reptype',
             'gz.msgs.Boolean', '--timeout', str(SERVICE_TIMEOUT_MS), '--req', request],
            env=self.env, capture_output=True, text=True)
        if 'data: true' not in result.stdout:
            raise RuntimeError(f'Gazebo refused {name}: {result.stdout.strip()} {result.stderr.strip()}')

    def spawn(self, path):
        self.service('create', 'gz.msgs.EntityFactory', f'sdf_filename: "{path}"')

    def move(self, name, pose):
        x, y, z, roll, pitch, yaw = pose
        qx, qy, qz, qw = rpy_quaternion(roll, pitch, yaw)
        self.service('set_pose', 'gz.msgs.Pose', f'name: "{name}" position: {{x: {x} y: {y} z: {z}}} '
                                                 f'orientation: {{x: {qx} y: {qy} z: {qz} w: {qw}}}')

    def alive(self):
        return self.process.poll() is None

    def close(self):
        if self.process.poll() is None:
            self.process.terminate()
            try:
                self.process.wait(timeout=8)
            except subprocess.TimeoutExpired:
                self.process.kill()


def rpy_quaternion(roll, pitch, yaw):
    cr, sr, cp, sp = math.cos(roll / 2), math.sin(roll / 2), math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy,
            cr * cp * cy + sr * sp * sy)


def wait_for_world(session, timeout=900.0):
    """Wait until Gazebo reports the furniture's pose (the first run also downloads it from Fuel)."""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if not session.alive():
            raise RuntimeError('Gazebo stopped. Check the output above.')
        try:
            return session.poses(timeout=5.0)
        except RuntimeError:
            time.sleep(1.0)
    raise RuntimeError('Gazebo did not load the world in time.')


# ---- Window ----

class Row:
    def __init__(self, name, start, spot=None):
        self.name, self.start, self.saved = name, start, spot is not None
        self.pose = None  # in the host frame, from the last Read positions
        self.spot = spot or {}


def run_window(model, session, rows, spots_path, folder, measured):
    import tkinter as tk
    from tkinter import messagebox, ttk

    root = tk.Tk()
    root.title(f'Hiding spots: {model.name}')
    root.attributes('-topmost', True)
    replace = tk.BooleanVar(value=bool(read_file(spots_path).get(model.name, {}).get('replace_measured')))
    status = tk.StringVar(value='Gazebo is paused. Move targets into hiding places, then Read positions.')
    table = ttk.Frame(root, padding=8)
    table.grid(row=0, column=0, sticky='nsew')
    widgets = []

    def header():
        for col, text in enumerate(('Target', 'Keep', 'View', '± xy (cm)', '± yaw (°)', 'Note', 'Pose in furniture frame')):
            ttk.Label(table, text=text, font=('TkDefaultFont', 9, 'bold')).grid(row=0, column=col, sticky='w', padx=4)

    def add_row(row):
        r = len(widgets) + 1
        keep = tk.BooleanVar(value=row.saved)
        view = tk.StringVar(value=row.spot.get('view', 'open'))
        jxy = tk.StringVar(value=f"{100 * row.spot.get('jitter_xy', DEFAULT_JITTER_XY):g}")
        jyaw = tk.StringVar(value=f"{row.spot.get('jitter_yaw_deg', DEFAULT_JITTER_YAW):g}")
        note = tk.StringVar(value=row.spot.get('note', ''))
        pose = tk.StringVar(value='saved spot' if row.saved else 'parked')
        ttk.Label(table, text=row.name).grid(row=r, column=0, sticky='w', padx=4)
        ttk.Checkbutton(table, variable=keep).grid(row=r, column=1)
        ttk.Combobox(table, textvariable=view, values=gw.PLACED_VIEWS, width=6, state='readonly').grid(row=r, column=2)
        ttk.Entry(table, textvariable=jxy, width=6).grid(row=r, column=3)
        ttk.Entry(table, textvariable=jyaw, width=6).grid(row=r, column=4)
        ttk.Entry(table, textvariable=note, width=18).grid(row=r, column=5)
        ttk.Label(table, textvariable=pose, width=44).grid(row=r, column=6, sticky='w', padx=4)
        widgets.append(dict(row=row, keep=keep, view=view, jxy=jxy, jyaw=jyaw, note=note, pose=pose))

    def read_positions():
        try:
            poses = session.poses()
        except RuntimeError as e:
            status.set(str(e))
            return False
        host = poses['host']
        if abs(host[3]) > 0.01 or abs(host[4]) > 0.01:
            status.set('The furniture has been tilted. Put it back upright (roll and pitch 0) and read again.')
            return False
        moved = 0
        for w in widgets:
            row = w['row']
            if row.name not in poses:
                w['pose'].set('not in the world')
                row.pose = None
                continue
            world = poses[row.name]
            row.pose = to_host_frame(host, world)
            if not row.saved and math.dist(world[:3], row.start[:3]) > MOVED and not w['keep'].get():
                w['keep'].set(True)
                moved += 1
            x, y, z, ro, pi, ya = row.pose
            w['pose'].set(f'{x:+.3f} {y:+.3f} {z:+.3f} m  r{math.degrees(ro):+.0f} p{math.degrees(pi):+.0f} '
                          f'y{math.degrees(ya):+.0f}°')
        status.set(f'Read {len(widgets)} targets' + (f'; {moved} newly moved, ticked to keep.' if moved else '.'))
        return True

    def save():
        if not read_positions():
            return
        spots = []
        try:
            for w in widgets:
                if w['keep'].get() and w['row'].pose is not None:
                    spots.append(spot_entry(w['row'].pose, w['view'].get(), float(w['jxy'].get()) / 100,
                                            float(w['jyaw'].get()), 0.0, w['note'].get().strip()))
        except ValueError:
            status.set('Jitter must be a number.')
            return
        save_spots(spots_path, model.name, spots, replace.get())
        for w in widgets:
            w['row'].saved = w['keep'].get()
        status.set(f'Saved {len(spots)} spot(s) for {model.name} to {spots_path}.')

    def add_target():
        names = {w['row'].name for w in widgets}
        k = len(widgets)
        while f'target_{k}' in names:
            k += 1
        name, start = f'target_{k}', parking(model, sum(1 for w in widgets if not w['row'].saved))
        path = Path(folder) / f'{name}.sdf'
        target_sdf(name, start).write(path, encoding='unicode')
        try:
            session.spawn(path)
        except RuntimeError as e:
            status.set(str(e))
            return
        add_row(Row(name, start))
        status.set(f'Added {name} in front of the furniture.')

    def quit_editor():
        if messagebox.askyesno('Quit', 'Close the editor and Gazebo? Unsaved changes are lost.'):
            root.destroy()

    header()
    for row in rows:
        add_row(row)
    buttons = ttk.Frame(root, padding=(8, 0, 8, 8))
    buttons.grid(row=1, column=0, sticky='w')
    ttk.Button(buttons, text='Read positions', command=read_positions).grid(row=0, column=0, padx=4)
    ttk.Button(buttons, text='Add target', command=add_target).grid(row=0, column=1, padx=4)
    ttk.Button(buttons, text='Save', command=save).grid(row=0, column=2, padx=4)
    ttk.Button(buttons, text='Quit', command=quit_editor).grid(row=0, column=3, padx=4)
    text = f'Replace measured spots ({measured} built in)' if measured else 'Replace measured spots (none built in)'
    ttk.Checkbutton(buttons, text=text, variable=replace).grid(row=0, column=4, padx=12)
    ttk.Label(root, textvariable=status, foreground='grey', padding=(8, 0, 8, 8), wraplength=760).grid(
        row=2, column=0, sticky='w')
    root.protocol('WM_DELETE_WINDOW', quit_editor)

    def watch():
        if not session.alive():
            status.set('Gazebo has closed. Save is no longer possible; quit and open the editor again.')
            return
        root.after(1000, watch)

    root.after(1000, watch)
    root.mainloop()


# ---- Main ----

def list_models(spots_path):
    placed = {m.name: len(v) for m, v in gw.read_hiding_spots(spots_path)[0].items()} if Path(spots_path).is_file() \
        else {}
    print(f'{"Model":<55} {"measured":>8} {"placed":>7}')
    for name, m in sorted(gw.models_by_name().items()):
        print(f'{name:<55} {len(gw.HIDING_SPOTS.get(m, [])):>8} {placed.get(name, 0):>7}')


def find_model(name):
    models = gw.models_by_name()
    if name in models:
        return models[name]
    matches = [m for key, m in models.items() if key.lower() == name.lower()]
    if len(matches) == 1:
        return matches[0]
    matches = [m for key, m in models.items() if name.lower() in key.lower()]
    if len(matches) == 1:
        return matches[0]
    raise SystemExit(f'No single furniture model matches {name!r}. See --list.'
                     + (f' Matches: {", ".join(m.name for m in matches)}' if matches else ''))


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('model', nargs='?', help='furniture model name, as --list shows it (any unique part of it)')
    parser.add_argument('--list', action='store_true', help='list the furniture models and their spots')
    parser.add_argument('--spots-file', type=Path, default=gw.HIDING_SPOTS_FILE)
    parser.add_argument('--parked', type=int, default=PARKED, help='spare targets beside the furniture')
    parser.add_argument('--render-engine', help='Gazebo render engine, such as ogre or ogre2')
    parser.add_argument('--world-only', type=Path, metavar='SDF', help='write the editor world to SDF and stop')
    args = parser.parse_args()
    if args.list:
        list_models(args.spots_file)
        return
    if not args.model:
        parser.error('give a furniture model, or --list')
    model = find_model(args.model)
    spots = read_file(args.spots_file).get(model.name, {}).get('spots', [])
    tree, names = build_world(model, spots, max(args.parked, 0))
    if args.world_only:
        tree.write(args.world_only, encoding='unicode')
        print(f'Wrote {args.world_only} with {len(spots)} saved spot(s) and {args.parked} parked target(s).')
        return
    if not os.environ.get('DISPLAY') and not os.environ.get('WAYLAND_DISPLAY'):
        raise SystemExit('The editor needs a desktop session: run it from a terminal on the VM\'s desktop.')
    rows = [Row(name, None, spot) for name, spot in zip(names, spots)]
    rows += [Row(name, parking(model, k)) for k, name in enumerate(names[len(spots):])]
    hx, hy, hz, *_ = host_origin(model)
    for row, spot in zip(rows, spots):
        x, y, z, roll, pitch, yaw = spot['pose']
        row.start = (hx + x, hy + y, hz + z, roll, pitch, yaw)
    with tempfile.TemporaryDirectory(prefix='hiding-spots-') as folder:
        world_path = Path(folder) / 'editor.sdf'
        tree.write(world_path, encoding='unicode')
        print(f'Opening Gazebo with the {model.name} (the first time, it may download from Fuel)...', flush=True)
        session = Session(world_path, render_engine=args.render_engine)
        try:
            wait_for_world(session)
            measured = len(gw.HIDING_SPOTS.get(model, []))
            run_window(model, session, rows, args.spots_file, folder, measured)
        finally:
            session.close()


if __name__ == '__main__':
    try:
        main()
    except RuntimeError as e:
        sys.exit(f'Error: {e}')
