#!/usr/bin/env python3
"""Animate how generate_world.py builds a world, as a top-down video, from its --trace file.

    python3 generate_world.py --seed 7 --target-difficulty hard --trace trace.json
    python3 animate_generation.py trace.json --output generation.mp4

It plays the steps in this order: split the building, give rooms their types, join them with doors, keep
doorways clear, place furniture, decorate, start the drones, hide the targets, then compare the target
difficulties. Needs matplotlib and ffmpeg. --stills also saves a PNG at the end of each step.
"""
import argparse
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.animation import FFMpegWriter  # noqa: E402
from matplotlib.patches import Circle, Rectangle  # noqa: E402

FPS = 30
BACKGROUND = '#14161c'
FLOOR = '#262a34'
WALL = '#eceae6'
TEXT = '#f4f4f4'
MUTED = '#8d93a3'
ACCENT = '#4fc3f7'
TREE = '#81c784'
REJECTED = '#e57373'
EXTRA = '#ffb74d'
FURNITURE = '#b0bec5'
PROP = '#7e8a96'
DRONE = '#ffd54f'
TARGET = '#ff4f6d'
TYPE_COLOURS = {
    'bedroom': '#7e57c2', 'bathroom': '#26a69a', 'living_room': '#ef8a3c', 'kitchen': '#e5c13b',
    'dining_room': '#d8648a', 'cupboard': '#78909c', 'corridor': '#5c6bc0',
}
WALL_DRAWN = 0.14  # walls are drawn a little thicker than 0.1 m so they read at video size


def label(kind):
    return kind.replace('_', ' ')


def ease(t):
    return t * t * (3 - 2 * t)


class Timeline:
    """Actions that each run for some frames from a start frame, calling fn with eased progress 0 to 1."""

    def __init__(self):
        self.actions = []
        self.now = 0
        self.marks = []  # (frame, name) at the end of each step, for --stills

    def add(self, frames, fn, delay=0):
        self.actions.append((self.now + delay, max(1, frames), fn))

    def play(self, frames, fn):
        self.add(frames, fn)
        self.now += frames

    def wait(self, seconds):
        self.now += round(seconds * FPS)

    def mark(self, name):
        self.marks.append((self.now - 1, name))


class Animation:
    def __init__(self, trace, size, speed):
        self.trace = trace
        self.speed = speed
        self.events = trace['events']
        b = trace['building']
        self.width, self.depth = b['width'], b['depth']
        self.fig = plt.figure(figsize=(size[0] / 100, size[1] / 100), dpi=100, facecolor=BACKGROUND)
        self.ax = self.fig.add_axes([0.04, 0.04, 0.92, 0.80])
        self.ax.set_facecolor(BACKGROUND)
        pad = 0.6
        self.ax.set_xlim(-self.width / 2 - pad, self.width / 2 + pad)
        self.ax.set_ylim(-self.depth / 2 - pad, self.depth / 2 + pad)
        self.ax.set_aspect('equal')
        self.ax.axis('off')
        self.title = self.fig.text(0.05, 0.93, '', color=TEXT, fontsize=30, weight='bold', va='center')
        self.subtitle = self.fig.text(0.05, 0.875, '', color=MUTED, fontsize=17, va='center')
        self.counter = self.fig.text(0.95, 0.93, '', color=MUTED, fontsize=17, va='center', ha='right')
        self.fig.text(0.95, 0.875, f'seed {trace["seed"]}  ·  generator v{trace["generator_version"]}',
                      color=MUTED, fontsize=13, va='center', ha='right')
        self.tl = Timeline()
        self.room_fill = {}
        self.room_text = {}
        self.room_colour = {}
        self.patches = []  # shown only once their alpha is above 0, so hatching stays hidden too
        self.walls = {}  # wall name -> its line and where its doorways are open
        for e in self.of('wall'):
            x0, y0, x1, y1 = e['line']
            vertical = abs(x0 - x1) < 1e-6
            line, = self.ax.plot([], [], color=WALL, linewidth=5 if e['outer'] else 3, solid_capstyle='butt',
                                 zorder=20)
            self.walls[e['name']] = {'line': line, 'axis': 'x' if vertical else 'y', 'coord': x0 if vertical else y0,
                                     'span': sorted((y0, y1) if vertical else (x0, x1)), 'gaps': {}, 'drawn': 0.0}

    def frames(self, seconds):
        return max(1, round(seconds * FPS / self.speed))

    # Small helpers that make an artist and an action to show it.

    def patch(self, artist, z):
        artist.set_zorder(z)
        artist.set_alpha(0)
        self.ax.add_patch(artist)
        self.patches.append(artist)
        return artist

    def draw_wall(self, name, length=None):
        """Draw a wall from its start up to length (all of it if None), with a break at each open doorway."""
        w = self.walls[name]
        if length is not None:
            w['drawn'] = length
        s0, s1 = w['span']
        end = s0 + (s1 - s0) * w['drawn']
        along = [s0]
        for centre, width in sorted(w['gaps'].items()):
            along += [centre - width / 2, math.nan, centre + width / 2]
        along.append(s1)
        along = [min(a, end) if not math.isnan(a) else a for a in along]
        across = [w['coord'] if not math.isnan(a) else math.nan for a in along]
        w['line'].set_data((across, along) if w['axis'] == 'x' else (along, across))

    def fade(self, artist, seconds, to=1.0, frm=0.0, delay=0):
        self.tl.add(self.frames(seconds), lambda t: artist.set_alpha(frm + (to - frm) * t), self.frames(delay)
                    if delay else 0)

    def step(self, title, subtitle=''):
        def show(t, title=title, subtitle=subtitle):
            self.title.set_text(title)
            self.subtitle.set_text(subtitle)
            self.counter.set_text('')
        self.tl.add(1, show)

    def say(self, text):
        self.tl.add(1, lambda t: self.subtitle.set_text(text))

    def count(self, text):
        self.tl.add(1, lambda t: self.counter.set_text(text))

    def of(self, kind):
        return [e for e in self.events if e['event'] == kind]

    # The steps.

    def building(self):
        self.step('Procedural world generation', f'A {self.width:g} × {self.depth:g} m building, '
                                                 'built from one random seed')
        floor = self.patch(Rectangle((-self.width / 2, -self.depth / 2), self.width, self.depth,
                                     facecolor=FLOOR, edgecolor='none'), 1)
        self.fade(floor, 0.6)
        outer = [name for name, e in zip(self.walls, self.of('wall')) if e['outer']]
        self.tl.play(self.frames(0.8), lambda t: [self.draw_wall(name, t) for name in outer])
        self.tl.wait(1.0 / self.speed)
        self.tl.mark('building')

    def splits(self):
        splits = self.of('split')
        self.step('1. Split the space', 'Binary space partitioning: cut each area in two until rooms are '
                                        'between 3 and 9 m')
        for n, e in enumerate(splits):
            x, y, w, h = e['rect']
            region = self.patch(Rectangle((x, y), w, h, facecolor=ACCENT, edgecolor='none'), 2)
            if e['corridor']:
                a, b = e['at']
                strip = (Rectangle((a, y), b - a, h) if e['axis'] == 'x' else Rectangle((x, a), w, b - a))
                strip = self.patch(strip, 3)
                strip.set_facecolor(TYPE_COLOURS['corridor'])
            self.count(f'split {n + 1} of {len(splits)}')
            self.say('A corridor: two parallel walls 2 m apart' if e['corridor'] else
                     'Too big, so it must be split' if e.get('forced') else 'Small enough, but split by chance')

            def grow(t, names=e['walls']):
                for name in names:
                    self.draw_wall(name, t)
            self.tl.add(self.frames(0.25), lambda t, r=region: r.set_alpha(0.22 * t))
            self.tl.play(self.frames(0.55), grow)
            if e['corridor']:
                self.fade(strip, 0.3, to=0.35)
            self.tl.add(self.frames(0.4), lambda t, r=region: r.set_alpha(0.22 * (1 - t)))
            self.tl.wait(0.15 / self.speed)
        rooms = self.of('room')
        self.count(f'{len(rooms)} rooms')
        self.say(f'{len(splits)} cuts make {len(rooms)} rooms')
        self.tl.wait(1.2 / self.speed)
        self.tl.mark('splits')

    def room_patch(self, i):
        if i not in self.room_fill:
            x, y, w, h = next(r['rect'] for r in self.trace['final']['rooms'] if r['room'] == i)
            inset = 0.08
            self.room_fill[i] = self.patch(Rectangle((x + inset, y + inset), w - 2 * inset, h - 2 * inset,
                                                     facecolor='none', edgecolor='none'), 4)
            self.room_text[i] = self.ax.text(x + w / 2, y + h / 2, '', color=TEXT, fontsize=13, ha='center',
                                             va='center', zorder=30, weight='bold')
            self.room_text[i].set_alpha(0)
            self.room_colour[i] = None
        return self.room_fill[i]

    def set_type(self, i, kind, seconds=0.45):
        fill, text = self.room_patch(i), self.room_text[i]
        old = self.room_colour[i]
        self.room_colour[i] = kind

        def change(t, fill=fill, text=text, old=old, kind=kind):
            if kind is None:
                fill.set_alpha(0.55 * (1 - t))
                text.set_alpha(1 - t)
            else:
                fill.set_facecolor(TYPE_COLOURS[kind])
                fill.set_alpha(0.55 * t if old is None else 0.55)
                text.set_text(label(kind))
                text.set_alpha(t)
        self.tl.play(self.frames(seconds), change)

    def types(self):
        self.step('2. Give each room a type', 'Corridors and small cupboards first, then the rest by size')
        events = [e for e in self.events if e['event'] in ('type', 'type_counts')]
        for e in events:
            if e['event'] == 'type_counts':
                counts = ', '.join(f'{n} {label(k)}' + ('s' if n > 1 else '') for k, n in e['counts'].items())
                self.say(f'The rest: {counts}. Bigger rooms are likelier living rooms, smaller ones bathrooms')
                self.tl.wait(1.6 / self.speed)
                continue
            if e['why'] == 'weighted by size' and e.get('candidates'):
                top = max(e['weights']) or 1
                outlines = []
                for room, weight in zip(e['candidates'], e['weights']):
                    x, y, w, h = next(r['rect'] for r in self.trace['final']['rooms'] if r['room'] == room)
                    o = self.patch(Rectangle((x + 0.15, y + 0.15), w - 0.3, h - 0.3, facecolor='none',
                                             edgecolor=TYPE_COLOURS[e['kind']], linewidth=3), 6)
                    outlines.append((o, weight / top))
                self.count(f'choosing a {label(e["kind"])}')
                self.tl.play(self.frames(0.35), lambda t, outlines=outlines: [o.set_alpha(a * t) for o, a in outlines])
                self.tl.add(self.frames(0.4), lambda t, outlines=outlines: [o.set_alpha(a * (1 - t))
                                                                           for o, a in outlines])
            elif e['kind'] is None:
                self.say(f'Undo: {e["why"]}')
            else:
                self.say(f'{label(e["kind"]).capitalize()}: {e["why"]}')
            self.set_type(e['room'], e['kind'])
        self.count('')
        self.tl.wait(1.0 / self.speed)
        self.tl.mark('types')

    def centre(self, i):
        x, y, w, h = next(r['rect'] for r in self.trace['final']['rooms'] if r['room'] == i)
        return x + w / 2, y + h / 2

    def doors(self):
        shared = self.of('shared_walls')[0]['walls']
        self.step('3. Join the rooms with doors', 'Every pair of rooms that share enough wall could have a door')
        edges = []
        for w in shared:
            (ax_, ay), (bx, by) = self.centre(w['rooms'][0]), self.centre(w['rooms'][1])
            mid = (w['coord'], (w['lo'] + w['hi']) / 2) if w['axis'] == 'x' else ((w['lo'] + w['hi']) / 2, w['coord'])
            line, = self.ax.plot([ax_, mid[0], bx], [ay, mid[1], by], color=MUTED, linewidth=2, linestyle=(0, (3, 3)),
                                 zorder=25, alpha=0)
            edges.append(line)
        nodes = []
        for r in self.trace['final']['rooms']:
            dot = self.patch(Circle(self.centre(r['room']), 0.18, facecolor=TEXT, edgecolor='none'), 26)
            nodes.append(dot)
        texts = list(self.room_text.values())
        self.tl.add(self.frames(0.5), lambda t: [txt.set_alpha(1 - t) for txt in texts])
        self.tl.play(self.frames(0.6), lambda t: [a.set_alpha(t * (0.8 if a in edges else 1)) for a in edges + nodes])
        self.tl.wait(0.8 / self.speed)
        self.say('Spanning tree: take the lightest walls that join new rooms. Bedrooms weigh more, so they join last')
        taken = 0
        for e in self.of('tree_edge'):
            line = edges[e['wall']]
            if e['taken']:
                taken += 1
                self.count(f'tree: {taken} doors')

                def take(t, line=line):
                    line.set_color(TREE)
                    line.set_linestyle('-')
                    line.set_linewidth(2 + 2 * t)
                    line.set_alpha(1)
                self.tl.play(self.frames(0.3), take)
            else:
                def reject(t, line=line):
                    line.set_color(REJECTED)
                    line.set_alpha(0.9 * (1 - t) + 0.15 * t)
                self.tl.play(self.frames(0.2), reject)
        self.tl.wait(0.6 / self.speed)
        b = self.trace['building']
        for e in self.of('door'):
            if e['why'] != 'spanning tree':
                self.say(f'Then: {e["why"]}')

                def extra(t, line=edges[e['wall']]):
                    line.set_color(EXTRA)
                    line.set_linestyle('-')
                    line.set_linewidth(4)
                    line.set_alpha(t)
                self.tl.play(self.frames(0.35), extra)
            self.cut_door(e, b['door_width'])
        self.tl.wait(0.8 / self.speed)
        self.tl.play(self.frames(0.6), lambda t: [a.set_alpha((1 - t) * 0.8) for a in edges + nodes])
        self.tl.add(self.frames(0.5), lambda t: [txt.set_alpha(t) for txt in texts])
        self.count(f'{len(self.of("door"))} doors')
        self.say('Every room can be reached; cupboards and bathrooms have exactly one door')
        self.tl.wait(1.2 / self.speed)
        self.tl.mark('doors')

    def cut_door(self, e, width):
        """Open a gap in the wall where the door goes."""
        name = next(n for n, w in self.walls.items() if w['axis'] == e['axis'] and abs(w['coord'] - e['coord']) < 1e-6
                    and w['span'][0] < e['centre'] < w['span'][1])

        def open_(t, name=name, centre=e['centre']):
            self.walls[name]['gaps'][centre] = width * t
            self.draw_wall(name)
        self.tl.play(self.frames(0.25), open_)

    def furniture(self):
        b = self.trace['building']
        doors = self.of('door')
        self.step('4. Keep doorways clear', f'A {b["door_width"] + 0.2:g} × {b["door_clearance"]:g} m area on '
                                            'each side of every door stays empty, so drones can fly through')
        zones = []
        half, depth = b['door_width'] / 2 + 0.1, b['door_clearance']
        for d in doors:
            if d['axis'] == 'x':
                r = Rectangle((d['coord'] - depth, d['centre'] - half), 2 * depth, 2 * half)
            else:
                r = Rectangle((d['centre'] - half, d['coord'] - depth), 2 * half, 2 * depth)
            r = self.patch(r, 5)
            r.set_facecolor('none')
            r.set_edgecolor(ACCENT)
            r.set_hatch('///')
            r.set_linewidth(1.5)
            zones.append(r)
        self.tl.play(self.frames(0.6), lambda t: [z.set_alpha(0.8 * t) for z in zones])
        self.tl.wait(1.2 / self.speed)
        self.tl.mark('clearance')

        items = self.of('furniture')
        self.step('5. Furnish each room', 'Each room type has a list: required pieces, then optional ones by '
                                          'chance. Each piece gets 30 tries to fit')
        fills = [self.room_fill[i] for i in self.room_fill]
        self.tl.add(self.frames(0.6), lambda t: [f.set_alpha(0.55 - 0.3 * t) for f in fills])
        texts = list(self.room_text.values())
        self.tl.add(self.frames(0.6), lambda t: [txt.set_alpha(1 - t) for txt in texts])
        tries = 0
        for n, e in enumerate(items):
            x0, y0, x1, y1 = e['rect']
            tries += e['tries']
            colour = PROP if e['prop'] else FURNITURE
            p = self.patch(Rectangle((x0, y0), x1 - x0, y1 - y0, facecolor=colour, edgecolor=BACKGROUND,
                                     linewidth=1), 10 + min(e['top'], 3))
            if e['placement'] == 'wall_hung':
                p.set_facecolor(EXTRA)
            self.count(f'{n + 1} pieces, {tries} tries')

            def pop(t, p=p, x0=x0, y0=y0, w=x1 - x0, h=y1 - y0):
                s = 0.6 + 0.4 * t
                p.set_bounds(x0 + w * (1 - s) / 2, y0 + h * (1 - s) / 2, w * s, h * s)
                p.set_alpha(t)
            self.tl.add(self.frames(0.3), pop)
            self.tl.wait(0.07 / self.speed)
        self.tl.wait(0.3 / self.speed)
        self.tl.play(self.frames(0.6), lambda t: [z.set_alpha(0.8 * (1 - t)) for z in zones])
        self.say(f'{sum(not e["prop"] for e in items)} pieces of furniture and {sum(e["prop"] for e in items)} props')
        self.tl.wait(1.2 / self.speed)
        self.tl.mark('furniture')

    def decor(self):
        floors = [e for e in self.of('decor') if e['kind'] in ('floor', 'rug', 'paint')]
        if not floors:
            return
        self.step('6. Decorate', 'Floor finishes, paint and rugs, from a palette for each room type')
        fills = [self.room_fill[i] for i in self.room_fill]
        self.tl.add(self.frames(0.6), lambda t: [f.set_alpha(0.25 * (1 - t)) for f in fills])
        for e in floors:
            patches = []
            for centre, size, colour in e['boxes']:
                if e['kind'] == 'paint' and size[2] < 1.0:
                    continue
                cx, cy, _ = centre
                w, d, _ = size
                if e['kind'] == 'paint':
                    w, d = max(w, 0.08), max(d, 0.08)
                z = {'floor': 1.5, 'rug': 3, 'paint': 19}[e['kind']]
                patches.append(self.patch(Rectangle((cx - w / 2, cy - d / 2), w, d, facecolor=colour,
                                                    edgecolor='none'), z))
            self.tl.add(self.frames(0.5), lambda t, ps=patches: [q.set_alpha(t) for q in ps])
            self.tl.wait(0.06 / self.speed)
        self.tl.wait(1.2 / self.speed)
        self.tl.mark('decor')

    def spawns(self):
        spawns = self.of('spawn')
        self.step('7. Start the drones', 'Three drones in one open room, 1.5 m apart, each facing at least 2 m '
                                         'of clear flight')
        for e in spawns:
            ring = self.patch(Circle((e['x'], e['y']), 0.4, facecolor=DRONE, edgecolor=BACKGROUND, linewidth=2), 40)
            dx, dy = math.cos(e['yaw']), math.sin(e['yaw'])
            arrow, = self.ax.plot([e['x'], e['x']], [e['y'], e['y']], color=DRONE, linewidth=3, zorder=39, alpha=0)
            self.tl.add(self.frames(0.4), lambda t, r=ring: r.set_alpha(t))

            def aim(t, arrow=arrow, e=e, dx=dx, dy=dy):
                arrow.set_alpha(1)
                arrow.set_data([e['x'], e['x'] + 2 * dx * t], [e['y'], e['y'] + 2 * dy * t])
            self.tl.add(self.frames(0.6), aim, self.frames(0.3))
            self.tl.wait(0.35 / self.speed)
        self.tl.wait(1.2 / self.speed)
        self.tl.mark('spawns')

    def target_markers(self, targets):
        rects = {e['name']: e['rect'] for e in self.of('furniture')}
        artists = []
        for t in targets:
            x, y = t['pose'][:2]
            mark = self.patch(Circle((x, y), 0.22, facecolor=TARGET, edgecolor=TEXT, linewidth=2), 45)
            ring = self.patch(Circle((x, y), 0.3, facecolor='none', edgecolor=TARGET, linewidth=3), 44)
            host = None
            if t.get('on') in rects:
                x0, y0, x1, y1 = rects[t['on']]
                host = self.patch(Rectangle((x0, y0), x1 - x0, y1 - y0, facecolor='none', edgecolor=TARGET,
                                            linewidth=3, linestyle='--'), 43)
            artists.append((mark, ring, host))
        return artists

    def show_targets(self, artists, seconds=0.5):
        def show(t):
            for mark, ring, host in artists:
                mark.set_alpha(t)
                ring.set_radius(0.3 + 0.9 * t)
                ring.set_alpha(1 - t)
                if host:
                    host.set_alpha(t)
        self.tl.play(self.frames(seconds), show)

    def hide_targets(self, artists):
        def hide(t):
            for mark, _, host in artists:
                mark.set_alpha(1 - t)
                if host:
                    host.set_alpha(1 - t)
        self.tl.play(self.frames(0.3), hide)

    def targets(self):
        targets = self.of('target')
        difficulty = targets[0]['difficulty'] if targets else 'easy'
        self.step('8. Place the targets', f'At least {self.trace["settings"]["min_targets"]}, never in the '
                                          'drones\' start room')
        artists = self.target_markers(targets)
        self.show_targets(artists, 0.8)
        self.count(f'{len(targets)} targets ({difficulty})')
        self.tl.wait(1.5 / self.speed)
        self.tl.mark('targets')
        variants = self.trace.get('targets_by_difficulty', {})
        if len(variants) < 2:
            return
        self.hide_targets(artists)
        notes = {'easy': 'Anywhere on free floor', 'medium': 'Free floor, close to furniture',
                 'hard': 'Hidden in or under furniture'}
        for level in ('easy', 'medium', 'hard'):
            if level not in variants:
                continue
            self.step('9. Target difficulty', f'{level.capitalize()}: {notes[level]}')
            self.count(level)
            shown = self.target_markers(variants[level])
            self.show_targets(shown)
            self.tl.wait(2.0 / self.speed)
            self.tl.mark(f'targets_{level}')
            if level != 'hard':
                self.hide_targets(shown)

    def build(self):
        self.building()
        self.splits()
        self.types()
        self.doors()
        self.furniture()
        self.decor()
        self.spawns()
        self.targets()
        self.tl.wait(2.0)

    def render(self, output, stills):
        self.build()
        total = max(start + frames for start, frames, _ in self.tl.actions)
        total = max(total, self.tl.now)
        marks = dict(self.tl.marks)
        actions = sorted(self.tl.actions, key=lambda a: a[0])
        done = [False] * len(actions)
        writer = FFMpegWriter(fps=FPS, codec='libx264', extra_args=['-pix_fmt', 'yuv420p', '-crf', '18'])
        with writer.saving(self.fig, str(output), dpi=100):
            for frame in range(total):
                for k, (start, frames, fn) in enumerate(actions):
                    if start > frame:
                        break
                    if done[k]:
                        continue
                    t = min(1.0, (frame - start + 1) / frames)
                    fn(ease(t))
                    done[k] = t >= 1.0
                for artist in self.patches:
                    artist.set_visible((artist.get_alpha() or 0) > 0.002)
                writer.grab_frame(facecolor=BACKGROUND)
                if stills and frame in marks:
                    self.fig.savefig(stills / f'{len(list(stills.glob("*.png"))):02d}_{marks[frame]}.png',
                                     facecolor=BACKGROUND)
                if frame % (FPS * 5) == 0:
                    print(f'  {frame / FPS:.0f} of {total / FPS:.0f} s', flush=True)
        return total


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('trace', type=Path, help='JSON file from generate_world.py --trace')
    parser.add_argument('--output', type=Path, default=Path('generation.mp4'))
    parser.add_argument('--size', default='1920x1080', help='video size in pixels, WIDTHxHEIGHT')
    parser.add_argument('--speed', type=float, default=1.0, help='play faster (2) or slower (0.5)')
    parser.add_argument('--stills', type=Path, help='also save a PNG at the end of each step into this folder')
    args = parser.parse_args()
    trace = json.loads(args.trace.read_text())
    size = tuple(int(v) for v in args.size.lower().split('x'))
    if args.stills:
        args.stills.mkdir(parents=True, exist_ok=True)
    animation = Animation(trace, size, args.speed)
    frames = animation.render(args.output, args.stills)
    print(f'Wrote {args.output}: {frames / FPS:.1f} s at {FPS} fps.')


if __name__ == '__main__':
    main()
