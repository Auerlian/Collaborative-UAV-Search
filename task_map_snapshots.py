"""Reconstruct task-map snapshots from recorded mission frames and map snapshots."""
from __future__ import annotations

import argparse
import bisect
import hashlib
import json
import time
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

EVENT_WORDS = ('waiting for ', ' is in the way', ' dropped ', 'crashed', 'localisation lost',
               'confirmed target', ': explore ', ': search ', ': verify target', ': check ')
COLOURS = {'explore': '#2975d2', 'search': '#ed6a2d', 'confirm': '#10a773', 'check': '#7052bc'}
DRONES = {'drone1': '#1868bf', 'drone2': '#079b77', 'drone3': '#e35d2f'}


def read_json(path):
    try:
        return json.loads(path.read_text())
    except (OSError, ValueError):
        return None


def render(frame, grid, note, map_ms, out):
    nx, ny = grid['shape']; ox, oy = grid['origin']; res = grid['res']
    # Grid values come from a recorded SLAM map; drone markers use navigation poses.
    im = Image.new('RGB', (1200, 860), '#f5f4f0'); draw = ImageDraw.Draw(im)
    known = [(i, j) for i in range(nx) for j in range(ny) if grid['codes'][i * ny + j] != '0']
    if not known:
        return False
    min_i, max_i = min(i for i, _ in known), max(i for i, _ in known) + 1
    min_j, max_j = min(j for _, j in known), max(j for _, j in known) + 1
    x0, y0 = ox + min_i * res - 0.5, oy + min_j * res - 0.5
    width, height = (max_i - min_i) * res + 1, (max_j - min_j) * res + 1
    scale = min(1130 / width, 675 / height)
    left = (1200 - width * scale) / 2
    bottom = 110 + (675 + height * scale) / 2
    def xy(x, y): return left + (x - x0) * scale, bottom - (y - y0) * scale
    font = None
    for font_path in ('/System/Library/Fonts/Supplemental/Arial.ttf',
                      '/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf'):
        try:
            font = ImageFont.truetype(font_path, 16)
            break
        except OSError:
            pass
    font = font or ImageFont.load_default()
    fill = {'1': '#ffffff', '2': '#ffffff', '3': '#f6d58a', '4': '#3b3a37'}
    codes = grid['codes']
    for i in range(nx):
        for j in range(ny):
            c = codes[i * ny + j]
            if c not in fill: continue
            x, y = xy(ox + i * res, oy + (j + 1) * res)
            draw.rectangle((x, y, x + res * scale + 1, y + res * scale + 1), fill=fill[c])
    for task in frame.get('tasks') or []:
        pos = task.get('xy'); kind = task.get('kind')
        if not pos or kind not in COLOURS: continue
        x, y = xy(*pos[:2]); colour = COLOURS[kind]; r = 5
        if kind == 'explore': draw.polygon([(x,y-r-2),(x-r,y+r),(x+r,y+r)], fill=colour)
        elif kind == 'confirm': draw.polygon([(x,y-r-2),(x-r,y),(x,y+r+2),(x+r,y)], fill=colour)
        elif kind == 'check': draw.rectangle((x-r,y-r,x+r,y+r), fill=colour)
        else: draw.ellipse((x-r,y-r,x+r,y+r), fill=colour)
    waiting = note.split(':', 1)[0]
    context = (frame.get('drones', {}).get(waiting) or {}).get('wait_context') or {}
    has_context = bool(context) and abs(context.get('t', -1e9) - frame.get('mission_t', 0)) <= 3
    if has_context:
        for key, colour in (('checked_path', '#aa25bb'), ('blocker_path', '#d11835')):
            points = context.get(key) or []
            if len(points) >= 2:
                draw.line([xy(*point[:2]) for point in points], fill=colour, width=4)
            elif len(points) == 1:
                x, y = xy(*points[0][:2])
                draw.ellipse((x - 6, y - 6, x + 6, y + 6), outline=colour, width=3)
    for name, drone in (frame.get('drones') or {}).items():
        pos = drone.get('nav')
        if not pos: continue
        x, y = xy(*pos[:2]); colour = DRONES.get(name, '#222222')
        draw.ellipse((x-8,y-8,x+8,y+8), fill=colour, outline='white', width=2)
        draw.text((x+10,y-12), name.upper(), font=font, fill=colour, stroke_width=1, stroke_fill='white')
    t = frame.get('mission_t', 0); age = frame['sim_t'] - map_ms / 1000
    draw.text((20, 15), f'Task map  |  Mission {t:.1f} s  |  {frame.get("run_id", "")}', font=font, fill='#1b2434')
    draw.text((20, 40), note[:140], font=font, fill='#1b2434')
    detail = 'Recorded checked path: magenta; blocker path: red.' if has_context else 'Actual route and blocker geometry were not recorded.'
    draw.text((20, 65), f'Navigation poses; map snapshot {age:.1f} s earlier. {detail}', font=font, fill='#4a5260')
    draw.text((20, 815), 'Blue: explore   Orange: search   Green: confirm   Purple: check   Dots: drones', font=font, fill='#263347')
    im.save(out)
    return True


def capture(run_dir):
    live = run_dir / 'live'; mission = read_json(run_dir / 'mission.json')
    if not mission: return 0
    try:
        lines = (live / 'frames.jsonl').read_text().splitlines()
        frames = []
        for line in lines:
            try:
                f = json.loads(line)
                if isinstance(f.get('mission_t'), (int, float)) and isinstance(f.get('sim_t'), (int, float)):
                    frames.append(f)
            except ValueError:
                pass
        maps = sorted((int(p.stem), p) for p in (live / 'explore').glob('*.json') if p.stem.isdigit())
    except OSError:
        return 0
    if not frames or not maps: return 0
    stamps = [f['mission_t'] for f in frames]; map_times = [x[0] for x in maps]
    out = run_dir / 'task-map-snapshots'; out.mkdir(exist_ok=True)
    made = 0
    for event in mission.get('notes') or []:
        text = event.get('note', ''); t = event.get('t')
        if not isinstance(t, (int, float)) or not any(word in text for word in EVENT_WORDS): continue
        key = hashlib.sha256(f'{t}:{text}'.encode()).hexdigest()[:10]
        png = out / f'{int(t * 1000):08d}-{key}.png'
        if png.exists(): continue
        i = bisect.bisect_left(stamps, t)
        if i >= len(frames) or frames[i]['mission_t'] - t > 2: continue
        frame = frames[i]; k = bisect.bisect_right(map_times, int(frame['sim_t'] * 1000)) - 1
        if k < 0: continue
        map_ms, map_path = maps[k]; grid = read_json(map_path)
        if not grid or not grid.get('shape') or not grid.get('codes'): continue
        if not render(frame, grid, text, map_ms, png): continue
        png.with_suffix('.json').write_text(json.dumps({'event': event, 'frame_mission_t': frame['mission_t'],
            'frame_sim_t': frame['sim_t'], 'map_sim_t': map_ms / 1000, 'drones': frame.get('drones'),
            'tasks': frame.get('tasks'), 'limitation': 'Reconstructed from recorded navigation poses and an earlier map; blocker geometry is available only in newer recordings with wait_context.'}, indent=2))
        made += 1
    return made


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path); parser.add_argument('--watch', action='store_true')
    args = parser.parse_args()
    while True:
        count = capture(args.run)
        if count: print(f'Created {count} task-map snapshots in {args.run}', flush=True)
        if not args.watch: break
        time.sleep(10)


def watch(run_dir, stop):
    """Create event snapshots until the live feed stops, without blocking it."""
    while not stop.wait(10):
        try:
            capture(run_dir)
        except (OSError, ValueError, KeyError, IndexError) as error:
            print(f'Task-map snapshot skipped: {error}', flush=True)


if __name__ == '__main__': main()
