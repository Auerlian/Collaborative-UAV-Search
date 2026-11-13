"""Control panel for generating worlds, running the simulation and capturing datasets: python3 control_panel.py.

Each button runs one of the project's scripts with the options set in the window, and shows its output below.
Start the panel from a terminal with ROS 2 sourced, so the scripts it runs can find Gazebo and ROS.
Needs Tkinter: sudo apt install python3-tk
"""
from dataclasses import fields
import json
import math
import os
from pathlib import Path
import queue
import random
import shutil
import signal
import subprocess
import sys
import threading
import tkinter as tk
from tkinter import filedialog, ttk
import xml.etree.ElementTree as ET

import capture_dataset as cd
import generate_world as gw
import target_mode as tm
import target_views as tv


ROOT = Path(__file__).resolve().parent
PREFERENCES = ROOT / '.control_panel.json'  # remembers choices between sessions; not committed
DEFAULT_ENGINE = 'default'
RENDER_ENGINES = (DEFAULT_ENGINE, 'ogre', 'ogre2')  # Gazebo's own default is ogre2
PAD = {'padx': 6, 'pady': 3}
SETTING_HELP = {  # shown next to each world setting
    'width': 'm, along x',
    'depth': 'm, along y',
    'min_room': 'm, smallest room side',
    'max_room': 'm, larger areas are always split',
    'split_chance': '0 to 1',
    'corridor_chance': '0 to 1',
    'grid': 'm, walls snap to this',
    'cupboard_area': 'm², this size or smaller is a cupboard',
    'extra_door_chance': '0 to 1, per wall left out of the tree',
    'min_targets': 'fewest search targets',
    'extra_target_chance': '0 to 1, per room after the minimum',
    'group_chance': '0 to 1, one room gets 2-4 targets',
    'detail': 'basic, decorated or full',
    'target_difficulty': 'how hidden the targets are',
}
CHOICES = {'detail': gw.DETAIL_LEVELS, 'target_difficulty': gw.TARGET_DIFFICULTIES}  # settings picked from a list


def flag(name):
    return '--' + name.replace('_', '-')


class Job:
    """One running script, with its output copied line by line onto a queue."""

    def __init__(self, name, command, lines):
        env = os.environ.copy()
        env['PYTHONUNBUFFERED'] = '1'
        self.name = name
        self.process = subprocess.Popen(command, cwd=ROOT, env=env, text=True, stdout=subprocess.PIPE,
                                        stderr=subprocess.STDOUT, start_new_session=True)
        threading.Thread(target=self.read, args=(lines,), daemon=True).start()

    def read(self, lines):
        for line in self.process.stdout:
            lines.put(f'[{self.name}] {line}')
        lines.put(f'[{self.name}] finished with exit code {self.process.wait()}\n')

    def running(self):
        return self.process.poll() is None

    def stop(self):
        """Ask the whole job to stop as Ctrl+C would, so the scripts close Gazebo and their bridges."""
        if self.running():
            os.killpg(self.process.pid, signal.SIGINT)

    def kill(self):
        if self.running():
            os.killpg(self.process.pid, signal.SIGKILL)


class ControlPanel(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title('Collaborative UAV Search')
        self.minsize(820, 640)
        self.jobs = {}
        self.lines = queue.Queue()

        tools = 'found' if shutil.which('gz') and shutil.which('ros2') else 'NOT found: source ROS 2 before starting'
        top = ttk.Frame(self)
        top.pack(fill='x', **PAD)
        ttk.Label(top, text=f'Gazebo and ROS 2: {tools}').pack(side='left')
        self.render_engine = tk.StringVar(value=self.preferences().get('render_engine', DEFAULT_ENGINE))
        self.render_engine.trace_add('write', lambda *_: self.save_preferences())
        ttk.Combobox(top, textvariable=self.render_engine, values=RENDER_ENGINES, width=9).pack(side='right')
        ttk.Label(top, text='Gazebo render engine').pack(side='right', padx=6)
        tabs = ttk.Notebook(self)
        tabs.pack(fill='x', **PAD)
        tabs.add(self.world_tab(tabs), text='Generate world')
        tabs.add(self.simulation_tab(tabs), text='Run simulation')
        tabs.add(self.capture_tab(tabs), text='Capture dataset')
        tabs.add(self.targets_tab(tabs), text='Target dataset (YOLO)')

        log_frame = ttk.Frame(self)
        log_frame.pack(fill='both', expand=True, **PAD)
        bar = ttk.Frame(log_frame)
        bar.pack(fill='x')
        ttk.Label(bar, text='Output').pack(side='left')
        ttk.Button(bar, text='Clear', command=lambda: self.log.delete('1.0', 'end')).pack(side='right')
        self.log = tk.Text(log_frame, height=14, wrap='none', font='TkFixedFont')
        scroll = ttk.Scrollbar(log_frame, command=self.log.yview)
        self.log.configure(yscrollcommand=scroll.set)
        scroll.pack(side='right', fill='y')
        self.log.pack(fill='both', expand=True)

        self.protocol('WM_DELETE_WINDOW', self.close)
        self.poll = self.after(100, self.show_output)

    # ---- tabs -----------------------------------------------------------------------------------------------

    def world_tab(self, parent):
        tab = ttk.Frame(parent)
        defaults = gw.Settings()
        self.seed = tk.StringVar(value='0')
        ttk.Label(tab, text='Seed').grid(row=0, column=0, sticky='w', **PAD)
        ttk.Entry(tab, textvariable=self.seed, width=12).grid(row=0, column=1, sticky='w', **PAD)
        ttk.Button(tab, text='Random', command=lambda: self.seed.set(str(random.randrange(100000)))).grid(
            row=0, column=2, sticky='w', **PAD)

        self.settings = {}
        for row, field in enumerate(fields(gw.Settings), start=1):
            column = 0 if row <= 7 else 3
            grid_row = row if row <= 7 else row - 7
            self.settings[field.name] = tk.StringVar(value=str(getattr(defaults, field.name)))
            ttk.Label(tab, text=field.name.replace('_', ' ').capitalize()).grid(
                row=grid_row, column=column, sticky='w', **PAD)
            if field.name in CHOICES:
                entry = ttk.Combobox(tab, textvariable=self.settings[field.name], values=CHOICES[field.name],
                                     state='readonly', width=9)
            else:
                entry = ttk.Entry(tab, textvariable=self.settings[field.name], width=10)
            entry.grid(row=grid_row, column=column + 1, sticky='w', **PAD)
            ttk.Label(tab, text=SETTING_HELP.get(field.name, ''), foreground='grey').grid(
                row=grid_row, column=column + 2, sticky='w', **PAD)

        options = ttk.Frame(tab)
        options.grid(row=8, column=0, columnspan=6, sticky='w', **PAD)
        self.colour_rooms = tk.BooleanVar()
        self.no_furniture = tk.BooleanVar()
        ttk.Checkbutton(options, text='Tint floors by room type', variable=self.colour_rooms).pack(side='left')
        ttk.Checkbutton(options, text='No furniture', variable=self.no_furniture).pack(side='left', padx=12)

        self.world_file = tk.StringVar(value='world.sdf')
        self.path_row(tab, 9, 'Output file', self.world_file, 'start.py runs world.sdf', folder=False)

        buttons = ttk.Frame(tab)
        buttons.grid(row=10, column=0, columnspan=6, sticky='w', **PAD)
        ttk.Button(buttons, text='Generate', command=self.generate).pack(side='left')
        ttk.Button(buttons, text='Reset settings', command=self.reset_settings).pack(side='left', padx=6)
        return tab

    def simulation_tab(self, parent):
        tab = ttk.Frame(parent)
        self.drones = tk.IntVar(value=1)
        ttk.Label(tab, text='Drones').grid(row=0, column=0, sticky='w', **PAD)
        for column, count in enumerate((1, 3), start=1):
            ttk.Radiobutton(tab, text=str(count), value=count, variable=self.drones).grid(
                row=0, column=column, sticky='w', **PAD)
        self.no_gui = tk.BooleanVar()
        ttk.Checkbutton(tab, text='No Gazebo window (server only)', variable=self.no_gui).grid(
            row=1, column=0, columnspan=3, sticky='w', **PAD)
        ttk.Label(tab, text='Runs world.sdf with start.py. Generate into world.sdf first.', foreground='grey').grid(
            row=2, column=0, columnspan=4, sticky='w', **PAD)
        buttons = ttk.Frame(tab)
        buttons.grid(row=3, column=0, columnspan=4, sticky='w', **PAD)
        ttk.Button(buttons, text='Start simulation', command=self.start_simulation).pack(side='left')
        ttk.Button(buttons, text='Stop', command=lambda: self.stop('simulation')).pack(side='left', padx=6)

        ttk.Separator(tab).grid(row=4, column=0, columnspan=4, sticky='ew', pady=8)
        self.test_drone = tk.IntVar(value=0)
        ttk.Label(tab, text='Test drone').grid(row=5, column=0, sticky='w', **PAD)
        ttk.Spinbox(tab, from_=0, to=2, textvariable=self.test_drone, width=4).grid(row=5, column=1, sticky='w', **PAD)
        ttk.Button(tab, text='Take off, hover and land', command=self.run_test_drone).grid(
            row=5, column=2, sticky='w', **PAD)

        ttk.Separator(tab).grid(row=6, column=0, columnspan=4, sticky='ew', pady=8)
        self.view_file = tk.StringVar(value='world.sdf')
        self.path_row(tab, 7, 'View a world', self.view_file, 'opens it in Gazebo with no drones', folder=False)
        buttons = ttk.Frame(tab)
        buttons.grid(row=8, column=0, columnspan=4, sticky='w', **PAD)
        ttk.Button(buttons, text='Open in Gazebo', command=self.view_world).pack(side='left')
        ttk.Button(buttons, text='Close', command=lambda: self.stop('gazebo')).pack(side='left', padx=6)
        return tab

    def capture_tab(self, parent):
        tab = ttk.Frame(parent)
        self.mode = tk.StringVar(value='objects')
        ttk.Label(tab, text='Photograph').grid(row=0, column=0, sticky='w', **PAD)
        for column, mode in enumerate(('objects', 'rooms'), start=1):
            ttk.Radiobutton(tab, text=mode.capitalize(), value=mode, variable=self.mode,
                            command=self.fill_classes).grid(row=0, column=column, sticky='w', **PAD)

        ttk.Label(tab, text='Classes\n(none selected\n= all)').grid(row=1, column=0, sticky='nw', **PAD)
        self.classes = tk.Listbox(tab, selectmode='multiple', height=8, exportselection=False)
        self.classes.grid(row=1, column=1, columnspan=2, rowspan=6, sticky='nsew', **PAD)
        self.fill_classes()

        self.capture = {}
        entries = [
            ('count', 'Images per class', '100', ''),
            ('per_target', 'Per object or room', '3', 'before moving on; rare classes get up to 8'),
            ('width', 'Image width', str(cd.DEFAULT_IMAGE_SIZE[0]), 'px'),
            ('height', 'Image height', str(cd.DEFAULT_IMAGE_SIZE[1]), 'px'),
            ('fov', 'Field of view', f'{cd.DEFAULT_FOV:.2f}', 'degrees, horizontal'),
            ('pitch_min', 'Pitch from', '', 'degrees below flat; blank = default'),
            ('pitch_max', 'Pitch to', '', 'blank = same as from'),
            ('height_min', 'Camera height from', str(cd.DEFAULT_HEIGHTS[0]), 'm'),
            ('height_max', 'Camera height to', str(cd.DEFAULT_HEIGHTS[1]), 'm; same as from = fixed'),
            ('scan', 'Seeds to plan', str(cd.SCAN_SEEDS), 'best worlds are opened first'),
        ]
        for row, (key, label, value, hint) in enumerate(entries, start=1):
            self.capture[key] = tk.StringVar(value=value)
            ttk.Label(tab, text=label).grid(row=row, column=3, sticky='w', **PAD)
            ttk.Entry(tab, textvariable=self.capture[key], width=10).grid(row=row, column=4, sticky='w', **PAD)
            ttk.Label(tab, text=hint, foreground='grey').grid(row=row, column=5, sticky='w', **PAD)

        self.split = tk.StringVar(value='train')
        ttk.Label(tab, text='Split').grid(row=7, column=0, sticky='w', **PAD)
        splits = ttk.Frame(tab)
        splits.grid(row=7, column=1, columnspan=2, rowspan=2, sticky='w', **PAD)
        for split, text in (('train', f'Train (seeds below {cd.VAL_SEED_START})'),
                            ('val', f'Val ({cd.VAL_SEED_START}-{cd.TEST_SEED_START - 1})'),
                            ('test', f'Test (from {cd.TEST_SEED_START})')):
            ttk.Radiobutton(splits, text=text, value=split, variable=self.split).pack(anchor='w')
        self.capture_detail = tk.StringVar(value=gw.Settings().detail)
        ttk.Label(tab, text='Room detail').grid(row=9, column=0, sticky='w', **PAD)
        ttk.Combobox(tab, textvariable=self.capture_detail, values=gw.DETAIL_LEVELS, state='readonly', width=9).grid(
            row=9, column=1, sticky='w', **PAD)
        self.capture_difficulty = tk.StringVar(value=gw.Settings().target_difficulty)
        ttk.Label(tab, text='Target difficulty').grid(row=10, column=0, sticky='w', **PAD)
        ttk.Combobox(tab, textvariable=self.capture_difficulty, values=gw.TARGET_DIFFICULTIES, state='readonly',
                     width=9).grid(row=10, column=1, sticky='w', **PAD)
        self.dataset_folder = tk.StringVar(value='dataset')
        self.used_seeds = tk.StringVar(value='used_seeds.txt')
        self.path_row(tab, 11, 'Dataset folder', self.dataset_folder, '', folder=True)
        self.path_row(tab, 12, 'Used seeds file', self.used_seeds, 'seeds here are never used again', folder=False)
        self.plan_only = tk.BooleanVar()
        ttk.Checkbutton(tab, text='Plan only (no Gazebo, no seeds recorded)', variable=self.plan_only).grid(
            row=13, column=0, columnspan=3, sticky='w', **PAD)
        buttons = ttk.Frame(tab)
        buttons.grid(row=14, column=0, columnspan=6, sticky='w', **PAD)
        ttk.Button(buttons, text='Capture', command=self.run_capture).pack(side='left')
        ttk.Button(buttons, text='Stop', command=lambda: self.stop('capture')).pack(side='left', padx=6)
        return tab

    def targets_tab(self, parent):
        """Options for capture_dataset.py targets: a YOLO dataset of the search targets from drone views."""
        tab = ttk.Frame(parent)
        self.targets = {}

        def column(frame, title, entries):
            ttk.Label(frame, text=title, font='TkHeadingFont').grid(row=0, column=0, columnspan=3, sticky='w', **PAD)
            for row, (key, label, value, hint) in enumerate(entries, start=1):
                self.targets[key] = tk.StringVar(value=value)
                ttk.Label(frame, text=label).grid(row=row, column=0, sticky='w', **PAD)
                ttk.Entry(frame, textvariable=self.targets[key], width=12).grid(row=row, column=1, sticky='w', **PAD)
                ttk.Label(frame, text=hint, foreground='grey').grid(row=row, column=2, sticky='w', **PAD)

        def numbers(values, places=2):
            return ' '.join(f'{v:g}' if isinstance(v, int) else f'{round(v, places):g}' for v in values)

        top = ttk.Frame(tab)
        top.grid(row=0, column=0, columnspan=6, sticky='w')
        dataset, camera = ttk.Frame(top), ttk.Frame(top)
        dataset.grid(row=0, column=0, sticky='nw')
        camera.grid(row=0, column=1, sticky='nw', padx=12)
        column(dataset, 'Dataset', [
            ('total', 'Total images', str(tv.DEFAULT_TOTAL), 'all splits'),
            ('split_ratio', 'Train val test', numbers(tm.DEFAULT_SPLIT_RATIO), 'shares'),
            ('per_world', 'Most per world', str(tv.DEFAULT_PER_WORLD), 'images'),
            ('min_box', 'Smallest box', str(tv.DEFAULT_MIN_BOX), 'px, longest side'),
            ('distance_bins', 'Close / far at', numbers(tv.DEFAULT_DISTANCE_BINS), 'm'),
            ('max_distance', 'Max distance', f'{tv.DEFAULT_MAX_DISTANCE:g}', 'm'),
            ('difficulty_mix', 'Easy med hard', numbers(tm.DEFAULT_DIFFICULTY_MIX), 'weights'),
            ('group_chance', 'Group chance', f'{tm.DEFAULT_GROUP_CHANCE:g}', '2-4 targets in a room'),
        ])
        cam = tv.DroneCamera()
        column(camera, 'Drone camera', [
            ('image_size', 'Image size', numbers((cam.width, cam.height)), 'px, width height'),
            ('fov', 'Field of view', f'{math.degrees(cam.fov):.4f}', 'degrees, horizontal'),
            ('clip', 'Clip', numbers((cam.near, cam.far)), 'm, near far'),
            ('mount', 'Camera mount', numbers(cam.mount, 3), 'm from the drone, x y z'),
            ('gimbal', 'Gimbal pitch', numbers([math.degrees(a) for a in cam.pitch]), 'degrees below flat'),
            ('altitude', 'Drone height', numbers(cam.altitude), 'm, from to'),
        ])
        self.drone_sdf = tk.StringVar(value='drone.sdf')
        sdf_row = ttk.Frame(camera)
        sdf_row.grid(row=7, column=0, columnspan=3, sticky='w', **PAD)
        ttk.Entry(sdf_row, textvariable=self.drone_sdf, width=22).pack(side='left')

        def browse():
            chosen = filedialog.askopenfilename(initialdir=ROOT, filetypes=[('SDF', '*.sdf'), ('All', '*')])
            if chosen:
                self.drone_sdf.set(os.path.relpath(chosen, ROOT) if chosen.startswith(str(ROOT)) else chosen)

        ttk.Button(sdf_row, text='Browse', command=browse).pack(side='left', padx=4)
        ttk.Button(sdf_row, text='Copy from drone SDF', command=self.copy_drone_camera).pack(side='left')

        self.targets['quotas'] = tk.StringVar()
        ttk.Label(tab, text='Quotas').grid(row=1, column=0, sticky='w', **PAD)
        ttk.Entry(tab, textvariable=self.targets['quotas'], width=60).grid(row=1, column=1, columnspan=4, sticky='w',
                                                                           **PAD)
        defaults = ' '.join(f'{k}={q}' for k, (_, q) in tv.CATEGORIES.items())
        ttk.Label(tab, text=f'blank = {defaults}, scaled to the total', foreground='grey', wraplength=760).grid(
            row=2, column=0, columnspan=6, sticky='w', **PAD)
        options = ttk.Frame(tab)
        options.grid(row=3, column=0, columnspan=6, sticky='w', **PAD)
        ttk.Label(options, text='Make').pack(side='left')
        self.target_splits = {}
        for split in tm.SPLITS:
            self.target_splits[split] = tk.BooleanVar(value=True)
            ttk.Checkbutton(options, text=split, variable=self.target_splits[split]).pack(side='left', padx=4)
        ttk.Label(options, text='Room detail').pack(side='left', padx=(16, 4))
        self.target_detail = tk.StringVar(value=gw.Settings().detail)
        ttk.Combobox(options, textvariable=self.target_detail, values=gw.DETAIL_LEVELS, state='readonly',
                     width=9).pack(side='left')
        self.target_plan_only = tk.BooleanVar()
        ttk.Checkbutton(options, text='Plan only', variable=self.target_plan_only).pack(side='left', padx=16)
        self.target_folder = tk.StringVar(value='dataset')
        self.target_seeds = tk.StringVar(value='used_seeds.txt')
        self.path_row(tab, 4, 'Dataset folder', self.target_folder, 'saves to <folder>/targets', folder=True)
        self.path_row(tab, 5, 'Used seeds file', self.target_seeds, 'shared with the other captures', folder=False)
        buttons = ttk.Frame(tab)
        buttons.grid(row=6, column=0, columnspan=6, sticky='w', **PAD)
        ttk.Button(buttons, text='Capture', command=lambda: self.run('targets', self.targets_command())).pack(
            side='left')
        ttk.Button(buttons, text='Stop', command=lambda: self.stop('targets')).pack(side='left', padx=6)
        ttk.Label(buttons, text='Running it again carries on where it stopped.', foreground='grey').pack(
            side='left', padx=6)
        return tab

    def copy_drone_camera(self):
        """Fill the camera settings from the drone SDF's camera sensor."""
        try:
            values = tv.read_drone_camera(ROOT / self.drone_sdf.get().strip())
        except (OSError, ValueError, ET.ParseError) as error:
            self.write(f'Could not read the drone camera: {error}\n')
            return
        cam = tv.DroneCamera(**values)
        self.targets['image_size'].set(f'{cam.width} {cam.height}')
        self.targets['fov'].set(f'{math.degrees(cam.fov):.4f}')
        self.targets['clip'].set(f'{cam.near:g} {cam.far:g}')
        self.targets['mount'].set(' '.join(f'{v:g}' for v in cam.mount))
        self.write(f'Copied the camera from {self.drone_sdf.get().strip()}: {cam.width} x {cam.height} px, '
                   f'{math.degrees(cam.fov):.1f} degrees, mount {cam.mount}. Its gimbal and height stay as set.\n')

    def targets_command(self):
        t = {key: variable.get().split() for key, variable in self.targets.items()}
        command = [sys.executable, 'capture_dataset.py', 'targets', '--total', *t['total'],
                   '--split-ratio', *t['split_ratio'], '--per-world', *t['per_world'], '--min-box', *t['min_box'],
                   '--distance-bins', *t['distance_bins'], '--max-distance', *t['max_distance'],
                   '--difficulty-mix', *t['difficulty_mix'], '--group-chance', *t['group_chance'],
                   '--image-size', *t['image_size'], '--fov', *t['fov'], '--clip', *t['clip'],
                   '--camera-mount', *t['mount'], '--gimbal-pitch', *t['gimbal'], '--altitude', *t['altitude'],
                   '--detail', self.target_detail.get(), '--output', self.target_folder.get().strip(),
                   '--used-seeds', self.target_seeds.get().strip()]
        for quota in t['quotas']:
            command += ['--quota', quota]
        splits = [split for split, chosen in self.target_splits.items() if chosen.get()]
        command += ['--splits'] + (splits or list(tm.SPLITS))
        if self.target_plan_only.get():
            command.append('--plan-only')
        return command + self.engine_option()

    def path_row(self, tab, row, label, variable, hint, folder):
        ttk.Label(tab, text=label).grid(row=row, column=0, sticky='w', **PAD)
        ttk.Entry(tab, textvariable=variable, width=36).grid(row=row, column=1, columnspan=3, sticky='w', **PAD)

        def browse():
            if folder:
                chosen = filedialog.askdirectory(initialdir=ROOT)
            else:
                chosen = filedialog.asksaveasfilename(initialdir=ROOT, initialfile=Path(variable.get()).name)
            if chosen:
                variable.set(os.path.relpath(chosen, ROOT) if chosen.startswith(str(ROOT)) else chosen)

        ttk.Button(tab, text='Browse', command=browse).grid(row=row, column=4, sticky='w', **PAD)
        ttk.Label(tab, text=hint, foreground='grey').grid(row=row, column=5, sticky='w', **PAD)

    def preferences(self):
        try:
            return json.loads(PREFERENCES.read_text())
        except (OSError, ValueError):
            return {}

    def save_preferences(self):
        try:
            PREFERENCES.write_text(json.dumps({'render_engine': self.render_engine.get().strip()}))
        except OSError:
            pass

    def engine_option(self):
        """The --render-engine option for anything that starts Gazebo, or nothing to let Gazebo choose."""
        engine = self.render_engine.get().strip()
        return [] if engine in ('', DEFAULT_ENGINE) else ['--render-engine', engine]

    def fill_classes(self):
        self.classes.delete(0, 'end')
        names = cd.model_names() if self.mode.get() == 'objects' else sorted(gw.CATALOGUE)
        for name in names:
            self.classes.insert('end', name)

    def reset_settings(self):
        defaults = gw.Settings()
        for name, variable in self.settings.items():
            variable.set(str(getattr(defaults, name)))

    # ---- commands -----------------------------------------------------------------------------------------

    def generate_command(self):
        command = [sys.executable, 'generate_world.py', '--seed', self.seed.get().strip()]
        for name, variable in self.settings.items():
            command += [flag(name), variable.get().strip()]
        if self.colour_rooms.get():
            command.append('--colour-rooms')
        if self.no_furniture.get():
            command.append('--no-furniture')
        return command + ['--output', self.world_file.get().strip()]

    def capture_command(self):
        c = {key: variable.get().strip() for key, variable in self.capture.items()}
        command = [sys.executable, 'capture_dataset.py', self.mode.get(), '--count', c['count'],
                   '--per-target', c['per_target'], '--scan', c['scan'], '--split', self.split.get(),
                   '--image-size', c['width'], c['height'], '--fov', c['fov'],
                   '--camera-height', c['height_min'], c['height_max'] or c['height_min'],
                   '--output', self.dataset_folder.get().strip(), '--used-seeds', self.used_seeds.get().strip(),
                   '--detail', self.capture_detail.get(), '--target-difficulty', self.capture_difficulty.get()]
        if c['pitch_min']:
            command += ['--pitch', c['pitch_min'], c['pitch_max'] or c['pitch_min']]
        chosen = [self.classes.get(i) for i in self.classes.curselection()]
        if chosen:
            command += ['--assets' if self.mode.get() == 'objects' else '--types'] + chosen
        if self.plan_only.get():
            command.append('--plan-only')
        return command + self.engine_option()

    def generate(self):
        self.run('generate', self.generate_command())

    def start_simulation(self):
        command = [sys.executable, 'start.py', '--drones', str(self.drones.get())] + self.engine_option()
        self.run('simulation', command + (['--no-gui'] if self.no_gui.get() else []))

    def run_test_drone(self):
        self.run('test drone', [sys.executable, 'test_drone.py', '--drone', str(self.test_drone.get())])

    def view_world(self):
        self.run('gazebo', ['gz', 'sim'] + self.engine_option() + [self.view_file.get().strip()])

    def run_capture(self):
        self.run('capture', self.capture_command())

    # ---- jobs ---------------------------------------------------------------------------------------------

    def run(self, name, command):
        job = self.jobs.get(name)
        if job and job.running():
            self.write(f'[{name}] is already running. Stop it first.\n')
            return
        self.write(f'[{name}] $ {" ".join(command)}\n')
        try:
            self.jobs[name] = Job(name, command, self.lines)
        except OSError as error:
            self.write(f'[{name}] could not start: {error}\n')

    def stop(self, name):
        job = self.jobs.get(name)
        if job and job.running():
            self.write(f'[{name}] stopping...\n')
            job.stop()
        else:
            self.write(f'[{name}] is not running.\n')

    def write(self, text):
        at_end = self.log.yview()[1] >= 0.999
        self.log.insert('end', text)
        if at_end:
            self.log.see('end')

    def show_output(self):
        try:
            while True:
                self.write(self.lines.get_nowait())
        except queue.Empty:
            pass
        self.poll = self.after(100, self.show_output)

    def close(self):
        self.after_cancel(self.poll)
        running = [job for job in self.jobs.values() if job.running()]
        for job in running:
            job.stop()
        for job in running:
            try:
                job.process.wait(timeout=10)
            except subprocess.TimeoutExpired:
                job.kill()
        self.destroy()


if __name__ == '__main__':
    ControlPanel().mainloop()
