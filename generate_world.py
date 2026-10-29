"""Generate a seeded indoor world of box rooms using BSP: python3 generate_world.py --seed 7."""
import argparse
from dataclasses import dataclass
from pathlib import Path
import random
import xml.etree.ElementTree as ET


ROOT = Path(__file__).resolve().parent
GENERATOR_VERSION = '0.2'

WALL_HEIGHT = 2.5
WALL_THICKNESS = 0.1
FLOOR_THICKNESS = 0.1
OUTER_WALL_COLOUR = '0.700 0.700 0.750 1'
INNER_WALL_COLOUR = '0.600 0.700 0.800 1'
FLOOR_COLOUR = '0.800 0.800 0.800 1'
GUI_GRID_SIZE = 20.0  # Gazebo always draws a 20 x 20 m, 1 m cell grid centred on the origin


@dataclass
class Rect:
    """Axis-aligned rectangle; x/y is the minimum corner, in metres."""
    x: float
    y: float
    w: float
    h: float


@dataclass
class Wall:
    """Straight wall centred on the line from (x0, y0) to (x1, y1)."""
    name: str
    x0: float
    y0: float
    x1: float
    y1: float
    colour: str


def snap(value, grid):
    return round(value / grid) * grid


def split_axis(rect, rng, min_room):
    """Choose 'x' (vertical wall) or 'y' (horizontal wall), or None if the rect cannot be split."""
    can_x = rect.w >= 2 * min_room
    can_y = rect.h >= 2 * min_room
    if can_x and can_y:
        # Split across the long side to avoid thin, corridor-like rooms.
        if rect.w > 1.25 * rect.h:
            return 'x'
        if rect.h > 1.25 * rect.w:
            return 'y'
        return rng.choice('xy')
    return 'x' if can_x else 'y' if can_y else None


def bsp(rect, rng, min_room, max_room, split_chance, grid, rooms, walls):
    """Recursively split rect, appending leaf rooms and the wall made by each split.

    Areas larger than max_room are always split. Smaller areas that could still be split are
    split with probability split_chance, so some stay large while others become small rooms.
    """
    axis = split_axis(rect, rng, min_room)
    fits = rect.w <= max_room and rect.h <= max_room
    if axis is None or (fits and rng.random() >= split_chance):
        rooms.append(rect)
        return
    name = f'wall_{len(walls)}'
    if axis == 'x':
        cut = snap(rng.uniform(rect.x + min_room, rect.x + rect.w - min_room), grid)
        walls.append(Wall(name, cut, rect.y, cut, rect.y + rect.h, INNER_WALL_COLOUR))
        first = Rect(rect.x, rect.y, cut - rect.x, rect.h)
        second = Rect(cut, rect.y, rect.x + rect.w - cut, rect.h)
    else:
        cut = snap(rng.uniform(rect.y + min_room, rect.y + rect.h - min_room), grid)
        walls.append(Wall(name, rect.x, cut, rect.x + rect.w, cut, INNER_WALL_COLOUR))
        first = Rect(rect.x, rect.y, rect.w, cut - rect.y)
        second = Rect(rect.x, cut, rect.w, rect.y + rect.h - cut)
    bsp(first, rng, min_room, max_room, split_chance, grid, rooms, walls)
    bsp(second, rng, min_room, max_room, split_chance, grid, rooms, walls)


def generate_layout(seed, width, depth, min_room, max_room, split_chance, grid):
    """Return (rooms, walls) for the seed, centred on the origin. The same arguments always give the same layout."""
    if min_room * 2 > max_room:
        raise ValueError('max_room must be at least twice min_room so oversized rooms can be split')
    rng = random.Random(seed)
    rooms, walls = [], []
    # Split from a corner at (0, 0) so cuts snap to the grid relative to the building edge.
    bsp(Rect(0.0, 0.0, width, depth), rng, min_room, max_room, split_chance, grid, rooms, walls)
    # Outer walls are lengthened by one thickness so the corners close.
    t = WALL_THICKNESS / 2
    walls += [
        Wall('south_wall', -t, 0.0, width + t, 0.0, OUTER_WALL_COLOUR),
        Wall('north_wall', -t, depth, width + t, depth, OUTER_WALL_COLOUR),
        Wall('west_wall', 0.0, -t, 0.0, depth + t, OUTER_WALL_COLOUR),
        Wall('east_wall', width, -t, width, depth + t, OUTER_WALL_COLOUR),
    ]
    # Shift everything so the building centre sits on the origin, under Gazebo's GUI grid.
    dx, dy = -width / 2, -depth / 2
    for room in rooms:
        room.x += dx
        room.y += dy
    for wall in walls:
        wall.x0 += dx
        wall.x1 += dx
        wall.y0 += dy
        wall.y1 += dy
    return rooms, walls


def sub(parent, tag, text=None, **attrs):
    element = ET.SubElement(parent, tag, attrs)
    if text is not None:
        element.text = text
    return element


def box_model(world, name, pose, size, colour):
    """Append a static box model, matching the structure used in world.sdf."""
    model = sub(world, 'model', name=name)
    sub(model, 'static', 'true')
    sub(model, 'pose', ' '.join(f'{v:.3f}' for v in pose) + ' 0 0 0')
    link = sub(model, 'link', name='link')
    size_text = ' '.join(f'{v:.3f}' for v in size)
    for tag, short in (('collision', 'c'), ('visual', 'v')):
        part = sub(link, tag, name=short)
        sub(sub(sub(part, 'geometry'), 'box'), 'size', size_text)
        if tag == 'visual':
            material = sub(part, 'material')
            sub(material, 'ambient', colour)
            sub(material, 'diffuse', colour)


def build_sdf(rooms, walls, width, depth, world_name):
    sdf = ET.Element('sdf', version='1.9')
    world = sub(sdf, 'world', name=world_name)
    physics = sub(world, 'physics', name='4ms', type='ignored')
    sub(physics, 'max_step_size', '0.004')
    sub(physics, 'real_time_factor', '1.0')
    sub(world, 'plugin', filename='gz-sim-physics-system', name='gz::sim::systems::Physics')
    sub(world, 'plugin', filename='gz-sim-scene-broadcaster-system', name='gz::sim::systems::SceneBroadcaster')
    sub(world, 'plugin', filename='gz-sim-user-commands-system', name='gz::sim::systems::UserCommands')
    sensors = sub(world, 'plugin', filename='gz-sim-sensors-system', name='gz::sim::systems::Sensors')
    sub(sensors, 'render_engine', 'ogre2')
    scene = sub(world, 'scene')
    sub(scene, 'ambient', '0.7 0.7 0.7 1')
    sub(scene, 'background', '0.8 0.85 0.9 1')
    light = sub(world, 'light', name='sun', type='directional')
    sub(light, 'pose', '0 0 8 0 0 0')
    sub(light, 'direction', '-0.4 0.2 -0.9')
    sub(light, 'diffuse', '0.9 0.9 0.9 1')

    # The floor stops at the outside face of the outer walls so it doesn't spill past the building.
    box_model(world, 'floor', (0.0, 0.0, -FLOOR_THICKNESS / 2),
              (width + WALL_THICKNESS, depth + WALL_THICKNESS, FLOOR_THICKNESS), FLOOR_COLOUR)
    for wall in walls:
        horizontal = wall.y0 == wall.y1
        length = abs(wall.x1 - wall.x0) if horizontal else abs(wall.y1 - wall.y0)
        size = (length, WALL_THICKNESS, WALL_HEIGHT) if horizontal else (WALL_THICKNESS, length, WALL_HEIGHT)
        centre = ((wall.x0 + wall.x1) / 2, (wall.y0 + wall.y1) / 2, WALL_HEIGHT / 2)
        box_model(world, wall.name, centre, size, wall.colour)
    ET.indent(sdf, space='  ')
    return ET.ElementTree(sdf)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seed', type=int, default=0)
    parser.add_argument('--width', type=float, default=20.0, help='building size along x (m)')
    parser.add_argument('--depth', type=float, default=15.0, help='building size along y (m)')
    parser.add_argument('--min-room', type=float, default=3.0, help='smallest room side (m)')
    parser.add_argument('--max-room', type=float, default=9.0, help='rooms larger than this are always split (m)')
    parser.add_argument('--split-chance', type=float, default=0.5,
                        help='chance of splitting a room that is already under --max-room (0 to 1)')
    parser.add_argument('--grid', type=float, default=0.5, help='walls are snapped to this grid (m)')
    parser.add_argument('--output', type=Path, default=ROOT / 'generated_world.sdf')
    args = parser.parse_args()

    rooms, walls = generate_layout(args.seed, args.width, args.depth, args.min_room, args.max_room,
                                   args.split_chance, args.grid)
    tree = build_sdf(rooms, walls, args.width, args.depth, 'generated_world')
    with open(args.output, 'w', encoding='utf-8') as f:
        f.write("<?xml version='1.0' encoding='UTF-8'?>\n")
        f.write(f'<!-- generate_world.py v{GENERATOR_VERSION}: seed={args.seed} width={args.width} '
                f'depth={args.depth} min_room={args.min_room} max_room={args.max_room} '
                f'split_chance={args.split_chance} grid={args.grid} -->\n')
        tree.write(f, encoding='unicode')
    print(f'Wrote {args.output} with {len(rooms)} rooms and {len(walls)} walls (seed {args.seed}).')
    for i, room in enumerate(rooms):
        print(f'  room_{i}: x={room.x:.1f} y={room.y:.1f} size={room.w:.1f} x {room.h:.1f} m')
    if max(args.width, args.depth) > GUI_GRID_SIZE:
        print(f'Note: Gazebo\'s GUI grid is {GUI_GRID_SIZE:.0f} m square, so it will not cover the whole map.')


if __name__ == '__main__':
    main()
