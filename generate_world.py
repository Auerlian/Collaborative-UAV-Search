"""Generate a seeded indoor world of rooms, corridors and doors using BSP: python3 generate_world.py --seed 7."""
import argparse
from dataclasses import asdict, dataclass, fields, replace
import json
import math
from pathlib import Path
import random
import xml.etree.ElementTree as ET

from furniture_catalogue import (BATHTUB, BED, BOOKSHELF, CATALOGUE, COFFEE_TABLE, FURNITURE, Model, PICTURE_HEIGHTS,
                                 SINGLE_BED, TABLE)


ROOT = Path(__file__).resolve().parent
GENERATOR_VERSION = '0.16'

WALL_HEIGHT = 2.5
WALL_THICKNESS = 0.1
FLOOR_THICKNESS = 0.1
CORRIDOR_WIDTH = 2.0
MIN_CORRIDOR_LENGTH = 6.0
DOOR_WIDTH = 1.0
DOOR_HEIGHT = 2.1
DOOR_MARGIN = 0.3  # minimum solid wall between a door and the end of the shared wall
DOOR_CLEARANCE = 1.0  # furniture stays this far back from a doorway, on both sides
WALL_GAP = 0.02  # gap between a wall and furniture placed against it
ITEM_GAP = 0.1  # minimum gap between two pieces of furniture
FRONT_GAP = 0.3  # gap between a 'front_of' item and the furniture it faces
CENTRE_CLEARANCE = 0.8  # 'centre' furniture stays this far from the walls
PLACEMENT_ATTEMPTS = 30
ON_OVERHANG = 0.04  # an item standing on furniture may stick out this far past its edge, like a TV on its stand
DRONE_RADIUS = 0.4  # the rotors in drone.sdf reach about 0.39 m from the drone's centre
SPAWN_COUNT = 3  # the most drones start.py can launch
SPAWN_CLEARANCE = 0.8  # a drone starts at least this far from walls and furniture
SPAWN_SPACING = 1.5  # minimum distance between two drones at the start
SPAWN_MIN_RUN = 2.0  # each drone must be able to fly this far straight ahead (its camera looks along +x)
SPAWN_HEIGHT = 0.06  # resting height used by start.py for the fixed room
SPAWN_GRID = 0.25
# The search target: a 0.43 m figure. The mesh is Y-up (glTF), so it is rolled 90 degrees to stand on the floor.
# size and centre are for the standing figure, measured from the mesh.
TARGET = Model('Target', 0, (0.14, 0.079, 0.433), (0.022, 0.0), None, path='models/target/meccha_chameleon.glb',
               roll=math.pi / 2)
SPAWN_IGNORE_ABOVE = 1.5  # things whose bottom is higher than this (ceiling lights) don't block a drone's start
OUTER_WALL_COLOUR = '0.700 0.700 0.750 1'
INNER_WALL_COLOUR = '0.600 0.700 0.800 1'
FLOOR_COLOUR = '0.800 0.800 0.800 1'
CEILING_COLOUR = '0.900 0.900 0.900 1'
GUI_GRID_SIZE = 20.0  # Gazebo always draws a 20 x 20 m, 1 m cell grid centred on the origin
EPS = 1e-6

CUPBOARD = 'cupboard'
CORRIDOR = 'corridor'
BATHROOM = 'bathroom'
BEDROOM = 'bedroom'
KITCHEN = 'kitchen'
DINING_ROOM = 'dining_room'
LIVING_ROOM = 'living_room'
GENERAL_TYPES = (BEDROOM, BATHROOM, LIVING_ROOM, KITCHEN, DINING_ROOM)
LEAF_TYPES = (CUPBOARD, BATHROOM)  # rooms with exactly one door, never passed through
SPAWN_ROOM_TYPES = (LIVING_ROOM, DINING_ROOM, KITCHEN, BEDROOM)  # open rooms, not dead ends or narrow corridors
# Preferred size of each type as a rank among the ordinary rooms: 0 is the smallest, 1 the largest.
# Rooms near the preferred rank are more likely, not certain, to get that type. Bedrooms take what is left.
SIZE_TARGETS = {LIVING_ROOM: 1.0, KITCHEN: 0.6, DINING_ROOM: 0.6, BATHROOM: 0.0}
SIZE_SPREAD = 0.3
BEDROOMS_PER_BATHROOM = 2.5
DINING_ROOM_CHANCE = 0.75
SECOND_LIVING_ROOM_CHANCE = 0.3
DINING_NEXT_TO_KITCHEN_BOOST = 3.0
BEDROOM_DOOR_PENALTY = 1.0  # added to a wall's random tree weight per bedroom it opens into
# Paint and floor colours per room type, as RGB. Each room picks one at random. The target is light grey (0.8),
# so none of the walls are that colour.
WALL_PALETTES = {
    BEDROOM: [(0.70, 0.78, 0.88), (0.74, 0.82, 0.72), (0.80, 0.76, 0.86), (0.93, 0.88, 0.76)],
    LIVING_ROOM: [(0.92, 0.87, 0.76), (0.86, 0.74, 0.64), (0.80, 0.82, 0.68), (0.70, 0.66, 0.60)],
    KITCHEN: [(0.96, 0.92, 0.74), (0.78, 0.88, 0.80), (0.95, 0.85, 0.72)],
    DINING_ROOM: [(0.45, 0.56, 0.48), (0.45, 0.52, 0.65), (0.66, 0.42, 0.38), (0.92, 0.87, 0.76)],
    BATHROOM: [(0.78, 0.88, 0.90), (0.72, 0.84, 0.80), (0.95, 0.94, 0.88)],
    CORRIDOR: [(0.86, 0.82, 0.74), (0.74, 0.72, 0.68), (0.82, 0.86, 0.80)],
    CUPBOARD: [(0.84, 0.80, 0.70), (0.66, 0.64, 0.60)],
}
WOOD = [(0.55, 0.40, 0.26), (0.68, 0.52, 0.36), (0.42, 0.30, 0.20), (0.74, 0.62, 0.46)]
TILES = [(0.88, 0.88, 0.86), (0.66, 0.70, 0.74), (0.58, 0.52, 0.46), (0.30, 0.32, 0.34)]
FLOOR_PALETTES = {
    BEDROOM: WOOD + [(0.55, 0.52, 0.50), (0.42, 0.46, 0.52)],  # wood, or carpet
    LIVING_ROOM: WOOD, DINING_ROOM: WOOD, CORRIDOR: WOOD,
    KITCHEN: TILES, BATHROOM: TILES,
    CUPBOARD: [(0.60, 0.60, 0.58)],
}
TEXTILES = [(0.62, 0.20, 0.18), (0.20, 0.30, 0.50), (0.85, 0.75, 0.55), (0.30, 0.45, 0.35), (0.50, 0.35, 0.55),
            (0.90, 0.88, 0.82), (0.25, 0.22, 0.20), (0.80, 0.55, 0.25)]
POSTER_COLOURS = [(0.90, 0.30, 0.20), (0.95, 0.70, 0.15), (0.15, 0.40, 0.70), (0.10, 0.55, 0.45), (0.10, 0.10, 0.12),
                  (0.98, 0.96, 0.90), (0.55, 0.20, 0.45), (0.95, 0.50, 0.40), (0.20, 0.20, 0.45)]
FRAME_COLOURS = [(0.08, 0.08, 0.08), (0.97, 0.97, 0.95), (0.45, 0.30, 0.18)]
FLOOR_LAYER = 0.004  # thickness of the floor finish laid over the base floor
PAINT_LAYER = 0.004  # thickness of the paint on each wall face
DECOR_CHANCES = {'rug': {BEDROOM: 0.7, LIVING_ROOM: 0.8, DINING_ROOM: 0.5}, 'runner': {CORRIDOR: 0.6},
                 'mat': {BATHROOM: 0.7, KITCHEN: 0.4}}
POSTERS = (1, 3)  # posters per bedroom
POSTER_CHANCE = 0.8  # chance of each poster

# Floor tint per room type for --colour-rooms, for checking types by eye.
ROOM_COLOURS = {
    CUPBOARD: '0.550 0.450 0.350 1',
    CORRIDOR: '0.600 0.600 0.600 1',
    'bedroom': '0.600 0.750 0.900 1',
    'bathroom': '0.550 0.850 0.850 1',
    'living_room': '0.650 0.850 0.600 1',
    'kitchen': '0.950 0.900 0.600 1',
    'dining_room': '0.950 0.750 0.550 1',
}
ROOM_COLOURS_RGB = {kind: tuple(float(v) for v in colour.split()[:3]) for kind, colour in ROOM_COLOURS.items()}


# How hidden the search targets are. easy: anywhere on free floor. medium: on free floor, mostly close to
# furniture. hard: inside or under furniture where it can, as in HIDING_SPOTS, otherwise as medium.
TARGET_DIFFICULTIES = ('easy', 'medium', 'hard')
MEDIUM_CANDIDATES = 40  # free-floor spots compared when choosing a medium target position
MEDIUM_FALLOFF = 0.25  # m; a spot this much further from furniture is e (2.7) times less likely
HIDE_ATTEMPTS = 20
GROUP_SIZE = (2, 4)  # targets in a group: several in one room, so a camera can see them together
GROUP_MIN_AREA = 9.0  # m²; smaller rooms don't take a group


@dataclass(frozen=True)
class HidingSpot:
    """Where a target can hide in a piece of furniture, in that furniture's own frame.

    pose is 'stand' (upright, bottom at z), 'poke' (upright inside it, with only the top showing above a surface at
    height z) or 'lie' (on its side, lengthways along the furniture's x axis, bottom at z; one of several z values).
    x and y are the ranges the target's centre may take. view says where a camera has to be to see it: above
    height h, below height h, or in front (on the furniture's -y side, for shelves).
    """
    pose: str
    x: tuple
    y: tuple
    z: tuple
    view: tuple


# Measured from the meshes: mattress tops, the bath's inner floor, table undersides and the bookshelf's boards.
HIDING_SPOTS = {
    BED: [HidingSpot('poke', (-0.44, 0.76), (-0.9, 0.3), (0.52,), ('above', 0.6))],
    SINGLE_BED: [HidingSpot('poke', (-0.5, 0.8), (-0.3, 0.3), (0.50,), ('above', 0.58))],
    BATHTUB: [HidingSpot('stand', (-0.55, 0.55), (-0.18, 0.22), (0.12,), ('above', 0.75))],
    TABLE: [HidingSpot('stand', (-0.5, 0.5), (-0.22, 0.22), (0.0,), ('below', 0.95))],
    COFFEE_TABLE: [HidingSpot('lie', (-0.1, 0.1), (-0.15, 0.15), (0.0,), ('below', 0.34))],
    BOOKSHELF: [HidingSpot('lie', (-0.2, 0.2), (-0.30, -0.12), (0.06, 0.44, 0.81), ('front',))],
}
POKE_OUT = (0.06, 0.14)  # m of a poking target that shows above the surface

# Hiding spots placed by hand with hiding_spot_editor.py, added to (or replacing) the measured ones above.
HIDING_SPOTS_FILE = ROOT / 'hiding_spots.json'
PLACED_VIEWS = ('open', 'above', 'front')


@dataclass(frozen=True)
class PlacedSpot:
    """A hiding spot placed by hand: the target's model origin and turn in the furniture's model frame.

    pose is (x, y, z, roll, pitch, yaw). jitter_xy (m, each way along x and y), jitter_z (m) and jitter_yaw (radians)
    move it a little at random each time it is used. view says where a camera can see it from: 'open' leaves it to
    the rendered images, 'above' only from above the furniture, 'front' only from the furniture's front.
    """
    pose: tuple
    jitter_xy: float = 0.0
    jitter_z: float = 0.0
    jitter_yaw: float = 0.0
    view: str = 'open'
    note: str = ''


PLACED_SPOTS = {}  # Model: [PlacedSpot], from HIDING_SPOTS_FILE
REPLACE_MEASURED = set()  # models whose HIDING_SPOTS entry the file switches off


def models_by_name():
    import furniture_catalogue as fc
    return {m.name: m for m in vars(fc).values() if isinstance(m, Model) and m is not TARGET}


def read_hiding_spots(path):
    """(spots, replace) from a hiding spots file: {model name: {'replace_measured': bool, 'spots': [...]}}."""
    data = json.loads(Path(path).read_text(encoding='utf-8'))
    models = models_by_name()
    spots, replace = {}, set()
    for name, entry in data.items():
        if name.startswith('_'):
            continue
        if name not in models:
            raise ValueError(f'{path}: no furniture model called {name!r}')
        m = models[name]
        if entry.get('replace_measured'):
            replace.add(m)
        for k, spot in enumerate(entry.get('spots', [])):
            pose = tuple(float(v) for v in spot['pose'])
            if len(pose) != 6 or spot.get('view', 'open') not in PLACED_VIEWS:
                raise ValueError(f'{path}: {name} spot {k} needs a pose of 6 numbers and a view from {PLACED_VIEWS}')
            spots.setdefault(m, []).append(PlacedSpot(
                pose, float(spot.get('jitter_xy', 0.0)), float(spot.get('jitter_z', 0.0)),
                math.radians(float(spot.get('jitter_yaw_deg', 0.0))), spot.get('view', 'open'), spot.get('note', '')))
    return spots, replace


def use_hiding_spots(path=HIDING_SPOTS_FILE):
    """Load the hand-placed spots that hard mode uses. A missing file means none."""
    global PLACED_SPOTS, REPLACE_MEASURED
    PLACED_SPOTS, REPLACE_MEASURED = read_hiding_spots(path) if Path(path).is_file() else ({}, set())


def spots_for(model):
    """Every hiding spot of a model: the measured ones (unless replaced), then the placed ones."""
    measured = [] if model in REPLACE_MEASURED else HIDING_SPOTS.get(model, [])
    return measured + PLACED_SPOTS.get(model, [])


use_hiding_spots()

# How dressed the rooms are. basic is furniture only, as before props and decoration were added; decorated adds
# paint, floor colours, rugs, mats and posters; full also adds the props.
DETAIL_LEVELS = ('basic', 'decorated', 'full')

# The step-by-step record written by --trace, for animating how a world is built (see GENERATION_TRACE.md).
# None means off. Tracing only reads what the generator does and draws no random numbers, so worlds are the same.
TRACE = None


def trace(event, **data):
    if TRACE is not None:
        TRACE.append({'event': event, **data})


@dataclass
class Settings:
    width: float = 20.0
    depth: float = 15.0
    min_room: float = 3.0
    max_room: float = 9.0
    split_chance: float = 0.5
    corridor_chance: float = 0.5
    grid: float = 0.5
    cupboard_area: float = 10.5
    extra_door_chance: float = 0.2
    min_targets: int = 3
    extra_target_chance: float = 0.1
    group_chance: float = 0.0  # chance that one room holds a group of GROUP_SIZE targets
    detail: str = 'full'  # one of DETAIL_LEVELS
    target_difficulty: str = 'easy'  # one of TARGET_DIFFICULTIES


@dataclass
class Rect:
    """Axis-aligned rectangle; x/y is the minimum corner, in metres."""
    x: float
    y: float
    w: float
    h: float
    corridor: bool = False


@dataclass
class Wall:
    """Straight wall centred on the line from (x0, y0) to (x1, y1)."""
    name: str
    x0: float
    y0: float
    x1: float
    y1: float
    colour: str


@dataclass
class SharedWall:
    """Part of a wall between rooms a and b that is long enough for a door.

    axis 'x' means the wall lies on the line x = coord and runs from y = lo to y = hi; axis 'y' is the reverse.
    """
    a: int
    b: int
    axis: str
    coord: float
    lo: float
    hi: float


@dataclass
class Door:
    a: int
    b: int
    axis: str
    coord: float
    centre: float


@dataclass
class Placed:
    """A piece of furniture: model origin at (x, y) turned by yaw, covering rect (x0, y0, x1, y1).

    z is the height of the bottom of its bounding box, and on is the Placed it stands on (or hides in), if any.
    A target lying down has a pitch, its own height, and the height of its origin; everything else is upright.
    view, for a hidden target, says where a camera can see it from (see HidingSpot).
    """
    model: object
    x: float
    y: float
    yaw: float
    rect: tuple
    z: float = 0.0
    on: object = None
    pitch: float = 0.0
    height: float = None
    origin_z: float = None
    view: tuple = None
    roll: float = 0.0
    hiding: str = None  # for a hidden target: the HidingSpot pose ('poke', 'stand', 'lie'), or 'placed'
    placement: str = None  # the catalogue rule that placed it ('wall', 'centre', 'on', ...), for --trace
    tries: int = 1  # positions tried before this one fitted, for --trace

    @property
    def top(self):
        return self.z + (self.height if self.height is not None else self.model.size[2])


@dataclass
class Decor:
    """Visual-only boxes that dress a room: paint, floor finish, rugs, mats and posters.

    Each box is ((x, y, z) centre, (x, y, z) size, (r, g, b) colour). Nothing collides with them.
    """
    name: str
    boxes: list


@dataclass
class Spawn:
    """Start pose of one drone: at (x, y) on the floor of the given room, facing along yaw."""
    x: float
    y: float
    yaw: float
    room: int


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


def cut(rect, axis, at, walls):
    """Split rect with a wall at x = at (axis 'x') or y = at (axis 'y'); return the two halves."""
    name = f'wall_{len(walls)}'
    if axis == 'x':
        walls.append(Wall(name, at, rect.y, at, rect.y + rect.h, INNER_WALL_COLOUR))
        return Rect(rect.x, rect.y, at - rect.x, rect.h), Rect(at, rect.y, rect.x + rect.w - at, rect.h)
    walls.append(Wall(name, rect.x, at, rect.x + rect.w, at, INNER_WALL_COLOUR))
    return Rect(rect.x, rect.y, rect.w, at - rect.y), Rect(rect.x, at, rect.w, rect.y + rect.h - at)


def bsp(rect, rng, s, rooms, walls, depth=0):
    """Recursively split rect, appending leaf rooms and the wall made by each split.

    Areas larger than max_room are always split. Smaller areas that could still be split are
    split with probability split_chance, so some stay large while others become small rooms.
    Large areas may instead be split by a corridor running the full length of the cut.
    """
    axis = split_axis(rect, rng, s.min_room)
    fits = rect.w <= s.max_room and rect.h <= s.max_room
    if axis is None or (fits and rng.random() >= s.split_chance):
        trace('room', room=len(rooms), rect=rect_list(rect), depth=depth,
              why='too small to split' if axis is None else 'left whole by chance')
        rooms.append(rect)
        return
    start, span, length = (rect.x, rect.w, rect.h) if axis == 'x' else (rect.y, rect.h, rect.w)
    room_for_corridor = span >= 2 * s.min_room + CORRIDOR_WIDTH and length >= MIN_CORRIDOR_LENGTH
    if room_for_corridor and rng.random() < s.corridor_chance:
        at = snap(rng.uniform(start + s.min_room, start + span - s.min_room - CORRIDOR_WIDTH), s.grid)
        first, rest = cut(rect, axis, at, walls)
        corridor, second = cut(rest, axis, at + CORRIDOR_WIDTH, walls)
        corridor.corridor = True
        trace('split', rect=rect_list(rect), axis=axis, at=[at, at + CORRIDOR_WIDTH], corridor=True, depth=depth,
              walls=[walls[-2].name, walls[-1].name])
        bsp(first, rng, s, rooms, walls, depth + 1)
        trace('room', room=len(rooms), rect=rect_list(corridor), depth=depth + 1, why='corridor')
        rooms.append(corridor)
        bsp(second, rng, s, rooms, walls, depth + 1)
        return
    at = snap(rng.uniform(start + s.min_room, start + span - s.min_room), s.grid)
    first, second = cut(rect, axis, at, walls)
    trace('split', rect=rect_list(rect), axis=axis, at=[at], corridor=False, depth=depth, walls=[walls[-1].name],
          forced=not fits)
    bsp(first, rng, s, rooms, walls, depth + 1)
    bsp(second, rng, s, rooms, walls, depth + 1)


def rect_list(rect):
    return [rect.x, rect.y, rect.w, rect.h]


def generate_layout(seed, s):
    """Return (rooms, walls) for the seed, centred on the origin. The same arguments always give the same layout."""
    if s.min_room * 2 > s.max_room:
        raise ValueError('max_room must be at least twice min_room so oversized rooms can be split')
    rng = random.Random(seed)
    rooms, walls = [], []
    first_event = len(TRACE) if TRACE is not None else 0
    # Split from a corner at (0, 0) so cuts snap to the grid relative to the building edge.
    bsp(Rect(0.0, 0.0, s.width, s.depth), rng, s, rooms, walls)
    # Outer walls are lengthened by one thickness so the corners close.
    t = WALL_THICKNESS / 2
    walls += [
        Wall('south_wall', -t, 0.0, s.width + t, 0.0, OUTER_WALL_COLOUR),
        Wall('north_wall', -t, s.depth, s.width + t, s.depth, OUTER_WALL_COLOUR),
        Wall('west_wall', 0.0, -t, 0.0, s.depth + t, OUTER_WALL_COLOUR),
        Wall('east_wall', s.width, -t, s.width, s.depth + t, OUTER_WALL_COLOUR),
    ]
    # Shift everything so the building centre sits on the origin, under Gazebo's GUI grid.
    dx, dy = -s.width / 2, -s.depth / 2
    for room in rooms:
        room.x += dx
        room.y += dy
    for wall in walls:
        wall.x0 += dx
        wall.x1 += dx
        wall.y0 += dy
        wall.y1 += dy
    for e in TRACE[first_event:] if TRACE is not None else []:  # the splits were traced before the shift
        e['rect'][0] += dx
        e['rect'][1] += dy
        if e['event'] == 'split':
            e['at'] = [at + (dx if e['axis'] == 'x' else dy) for at in e['at']]
    return rooms, walls


def find_shared_walls(rooms):
    """Return every pair of rooms whose shared wall is long enough to hold a door."""
    min_length = DOOR_WIDTH + 2 * DOOR_MARGIN
    shared = []
    for i, a in enumerate(rooms):
        for j in range(i + 1, len(rooms)):
            b = rooms[j]
            if abs(a.x + a.w - b.x) < EPS or abs(b.x + b.w - a.x) < EPS:
                axis, coord = 'x', b.x if abs(a.x + a.w - b.x) < EPS else a.x
                lo, hi = max(a.y, b.y), min(a.y + a.h, b.y + b.h)
            elif abs(a.y + a.h - b.y) < EPS or abs(b.y + b.h - a.y) < EPS:
                axis, coord = 'y', b.y if abs(a.y + a.h - b.y) < EPS else a.y
                lo, hi = max(a.x, b.x), min(a.x + a.w, b.x + b.w)
            else:
                continue
            if hi - lo >= min_length - EPS:
                shared.append(SharedWall(i, j, axis, coord, lo, hi))
    return shared


def neighbour_lists(count, shared):
    neighbours = [[] for _ in range(count)]
    for wall in shared:
        neighbours[wall.a].append(wall.b)
        neighbours[wall.b].append(wall.a)
    return neighbours


def components(rooms_in, neighbours):
    """Connected groups among the room indices in rooms_in, as a {room: group id} dict."""
    group = {}
    for start in sorted(rooms_in):
        if start in group:
            continue
        group[start] = start
        stack = [start]
        while stack:
            for j in neighbours[stack.pop()]:
                if j in rooms_in and j not in group:
                    group[j] = start
                    stack.append(j)
    return group


def assign_room_types(rooms, shared, rng, s):
    """Give each room a type, settling the constrained types (cupboard, corridor) first.

    A cupboard has exactly one door, so it may never be the only link between parts of the
    building, and it needs a non-cupboard neighbour to take that door. A corridor needs at
    least two doors, so it keeps at least two non-cupboard neighbours. Cupboards that break
    these rules are turned back into ordinary rooms, and then every ordinary room gets a type
    from fill_general_types.
    """
    neighbours = neighbour_lists(len(rooms), shared)
    types = [None] * len(rooms)
    for i, room in enumerate(rooms):
        if room.corridor:
            types[i] = CORRIDOR
            trace('type', room=i, kind=CORRIDOR, why='corridor strip')
        elif room.w * room.h <= s.cupboard_area:
            types[i] = CUPBOARD
            trace('type', room=i, kind=CUPBOARD, why=f'small ({room.w * room.h:.1f} m2)')

    def open_neighbours(i):
        return [j for j in neighbours[i] if types[j] != CUPBOARD]

    for i in range(len(rooms)):
        if types[i] == CORRIDOR:
            for j in neighbours[i]:
                if len(open_neighbours(i)) >= 2:
                    break
                if types[j] == CUPBOARD:
                    types[j] = None
                    trace('type', room=j, kind=None, why='a corridor needs it for a door')
            if len(open_neighbours(i)) < 2:
                types[i] = None
                trace('type', room=i, kind=None, why='corridor without two rooms to open into')

    while True:
        cupboards = [i for i in range(len(rooms)) if types[i] == CUPBOARD]
        core = {i for i in range(len(rooms)) if types[i] != CUPBOARD}
        if not core and cupboards:
            types[cupboards[0]] = None
            trace('type', room=cupboards[0], kind=None, why='every room was a cupboard')
            continue
        group = components(core, neighbours)
        stranded = [i for i in cupboards if not open_neighbours(i)]
        if len(set(group.values())) > 1:
            # Prefer a cupboard that joins two groups; otherwise grow a group so a bridge appears.
            bridges = [i for i in cupboards if len({group[j] for j in open_neighbours(i)}) >= 2]
            freed = (bridges or [i for i in cupboards if open_neighbours(i)])[0]
            types[freed] = None
            trace('type', room=freed, kind=None, why='only link between parts of the building')
        elif stranded:
            types[stranded[0]] = None
            trace('type', room=stranded[0], kind=None, why='only borders cupboards')
        else:
            break

    fill_general_types(rooms, types, neighbours, rng)
    return types


def door_rules_possible(types, neighbours):
    """True if every one-door room and corridor can get its doors with the whole building connected."""
    core = {i for i, kind in enumerate(types) if kind not in LEAF_TYPES}
    if not core or len(set(components(core, neighbours).values())) != 1:
        return False
    for i, kind in enumerate(types):
        open_count = sum(j in core for j in neighbours[i])
        if (kind in LEAF_TYPES and open_count == 0) or (kind == CORRIDOR and open_count < 2):
            return False
    return True


def pick_type_counts(n, rng):
    """How many of each ordinary type to use for n rooms.

    One kitchen, at least one living room, bedroom and bathroom, at most one dining room, and
    roughly one bathroom per BEDROOMS_PER_BATHROOM bedrooms. Small maps drop types from the end
    of (living room, kitchen, bedroom, bathroom).
    """
    counts = dict.fromkeys(GENERAL_TYPES, 0)
    for kind in (LIVING_ROOM, KITCHEN, BEDROOM, BATHROOM)[:n]:
        counts[kind] = 1
    rest = max(0, n - 4)
    if rest and rng.random() < DINING_ROOM_CHANCE:
        counts[DINING_ROOM] = 1
        rest -= 1
    if rest >= 3 and rng.random() < SECOND_LIVING_ROOM_CHANCE:
        counts[LIVING_ROOM] += 1
        rest -= 1
    if n >= 4:
        sleeping = counts[BEDROOM] + counts[BATHROOM] + rest
        counts[BATHROOM] = max(1, round(sleeping / (BEDROOMS_PER_BATHROOM + 1)))
        counts[BEDROOM] = sleeping - counts[BATHROOM]
    return counts


def fill_general_types(rooms, types, neighbours, rng):
    """Give every untyped room an ordinary type, in place, using weighted random choice by size.

    Types are placed living rooms first, then bathrooms, kitchen and dining room; bedrooms take
    the rooms left over. A bathroom only goes where its single door keeps the building
    connected. A type that fits nowhere is skipped and its room becomes a bedroom instead.
    """
    general = [i for i, kind in enumerate(types) if kind is None]
    counts = pick_type_counts(len(general), rng)
    trace('type_counts', rooms=general, counts={kind: n for kind, n in counts.items() if n})
    by_area = sorted(general, key=lambda i: (rooms[i].w * rooms[i].h, i))
    rank = {i: k / (len(by_area) - 1) if len(by_area) > 1 else 0.5 for k, i in enumerate(by_area)}
    for kind in (LIVING_ROOM, BATHROOM, KITCHEN, DINING_ROOM):
        for _ in range(counts[kind]):
            candidates = [i for i in general if types[i] is None]
            if kind in LEAF_TYPES:
                candidates = [i for i in candidates
                              if door_rules_possible(types[:i] + [kind] + types[i + 1:], neighbours)]
            if not candidates:
                continue
            weights = [math.exp(-((rank[i] - SIZE_TARGETS[kind]) / SIZE_SPREAD) ** 2) for i in candidates]
            if kind == DINING_ROOM:
                weights = [w * DINING_NEXT_TO_KITCHEN_BOOST if any(types[j] == KITCHEN for j in neighbours[i])
                           else w for w, i in zip(weights, candidates)]
            choice = rng.choices(candidates, weights)[0]
            types[choice] = kind
            trace('type', room=choice, kind=kind, why='weighted by size', candidates=candidates,
                  weights=[round(w, 4) for w in weights])
    for i in general:
        if types[i] is None:
            trace('type', room=i, kind=BEDROOM, why='left over')
        types[i] = types[i] or BEDROOM


def plan_doors(rooms, types, shared, rng, s):
    """Choose which shared walls get a door and where along the wall it goes.

    Rooms other than cupboards and bathrooms are joined by a minimum spanning tree (Kruskal's
    algorithm) over randomly weighted walls. Walls into bedrooms weigh more, so bedrooms are
    joined last and usually get one door rather than becoming a through-route. Each cupboard
    and bathroom then gets exactly one door, a kitchen and dining room that share a wall get a
    door between them, extra doors are added (never into bedrooms) to make loops, and corridors
    with fewer than two doors get more.
    """
    parent = list(range(len(rooms)))

    def root(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i

    def open_wall(k):
        return types[shared[k].a] not in LEAF_TYPES and types[shared[k].b] not in LEAF_TYPES

    def bedrooms(k):
        return (types[shared[k].a] == BEDROOM) + (types[shared[k].b] == BEDROOM)

    def door_count(i):
        return sum(i in (shared[k].a, shared[k].b) for k in chosen)

    chosen = set()
    why = {}  # wall -> why it got a door, in the order doors were chosen, for --trace
    weight = [rng.random() + BEDROOM_DOOR_PENALTY * bedrooms(k) for k in range(len(shared))]
    trace('shared_walls', walls=[{'rooms': [w.a, w.b], 'axis': w.axis, 'coord': w.coord, 'lo': w.lo, 'hi': w.hi,
                                  'weight': round(weight[k], 4), 'open': open_wall(k)} for k, w in enumerate(shared)])
    for k in sorted(range(len(shared)), key=lambda k: weight[k]):
        ra, rb = root(shared[k].a), root(shared[k].b)
        joins = open_wall(k) and ra != rb
        trace('tree_edge', wall=k, rooms=[shared[k].a, shared[k].b], weight=round(weight[k], 4), taken=joins,
              why='joins two groups' if joins else 'already joined' if open_wall(k) else 'one-door room')
        if joins:
            parent[ra] = rb
            chosen.add(k)
            why.setdefault(k, 'spanning tree')

    for i, kind in enumerate(types):
        if kind in LEAF_TYPES:
            options = [k for k, w in enumerate(shared)
                       if i in (w.a, w.b) and types[w.b if w.a == i else w.a] not in LEAF_TYPES]
            k = rng.choice(options)
            chosen.add(k)
            why.setdefault(k, f'only door of the {kind}')

    for k, w in enumerate(shared):
        if {types[w.a], types[w.b]} == {KITCHEN, DINING_ROOM}:
            chosen.add(k)
            why.setdefault(k, 'kitchen to dining room')

    for k in range(len(shared)):
        if k not in chosen and open_wall(k) and not bedrooms(k) and rng.random() < s.extra_door_chance:
            chosen.add(k)
            why.setdefault(k, 'extra door, makes a loop')

    for i, kind in enumerate(types):
        if kind == CORRIDOR:
            options = [k for k, w in enumerate(shared) if i in (w.a, w.b) and open_wall(k) and k not in chosen]
            rng.shuffle(options)
            options.sort(key=lambda k: -bedrooms(k))  # pop() takes walls that avoid bedrooms first
            while door_count(i) < 2:
                k = options.pop()
                chosen.add(k)
                why.setdefault(k, 'corridor needs two doors')

    doors = []
    for k in sorted(chosen):
        w = shared[k]
        offset = DOOR_MARGIN + DOOR_WIDTH / 2
        doors.append(Door(w.a, w.b, w.axis, w.coord, rng.uniform(w.lo + offset, w.hi - offset)))
    by_wall = dict(zip(sorted(chosen), doors))
    for k in why:  # in the order they were chosen
        d = by_wall[k]
        trace('door', door=doors.index(d), wall=k, rooms=[d.a, d.b], axis=d.axis, coord=d.coord, centre=d.centre,
              why=why[k])
    return doors


def door_counts(rooms, doors):
    count = [0] * len(rooms)
    for door in doors:
        count[door.a] += 1
        count[door.b] += 1
    return count


def validate(rooms, types, doors):
    """Raise ValueError if a room or door rule is broken or a room cannot be reached."""
    count = door_counts(rooms, doors)
    for i, kind in enumerate(types):
        if kind in LEAF_TYPES and count[i] != 1:
            raise ValueError(f'room_{i} is a {kind} with {count[i]} doors')
        if kind == CORRIDOR and count[i] < 2:
            raise ValueError(f'room_{i} is a corridor with {count[i]} doors')
    for kind in (KITCHEN, DINING_ROOM):
        if types.count(kind) > 1:
            raise ValueError(f'{types.count(kind)} rooms are a {kind}')
    door_links = neighbour_lists(len(rooms), doors)
    if len(set(components(set(range(len(rooms))), door_links).values())) != 1:
        raise ValueError('some rooms cannot be reached through doors')
    return count


SIDE_DIRECTIONS = {'+x': (1, 0), '-x': (-1, 0), '+y': (0, 1), '-y': (0, -1)}


def turn(x, y, yaw):
    c, s = round(math.cos(yaw)), round(math.sin(yaw))  # yaw is always a multiple of 90 degrees
    return c * x - s * y, s * x + c * y


def place_box(model, yaw, cx, cy):
    """Place model turned by yaw with its bounding box centred on (cx, cy)."""
    w, d = model.size[:2]
    if abs(math.sin(yaw)) > 0.5:
        w, d = d, w
    ox, oy = turn(*model.centre, yaw)
    return Placed(model, cx - ox, cy - oy, yaw, (cx - w / 2, cy - d / 2, cx + w / 2, cy + d / 2))


def yaw_for_back(model, direction):
    """Yaw that turns the model's back to point along direction (a unit (x, y) vector)."""
    bx, by = SIDE_DIRECTIONS[model.back or '-y']
    return (math.atan2(direction[1], direction[0]) - math.atan2(by, bx)) % (2 * math.pi)


def footprint(model, yaw):
    w, d = model.size[:2]
    return (d, w) if abs(math.sin(yaw)) > 0.5 else (w, d)


def propose(item, model, inside, placed, rng):
    """One random candidate position for model (item's model or an alternative) inside the rectangle inside."""
    x0, y0, x1, y1 = inside
    if item.placement == 'wall':
        direction = rng.choice(list(SIDE_DIRECTIONS.values()))  # from the room into the chosen wall
        yaw = yaw_for_back(model, direction)
        w, d = footprint(model, yaw)
        if w > x1 - x0 or d > y1 - y0:
            return None
        if direction[0]:
            cx = x1 - w / 2 - WALL_GAP if direction[0] > 0 else x0 + w / 2 + WALL_GAP
            cy = rng.uniform(y0 + d / 2, y1 - d / 2)
        else:
            cy = y1 - d / 2 - WALL_GAP if direction[1] > 0 else y0 + d / 2 + WALL_GAP
            cx = rng.uniform(x0 + w / 2, x1 - w / 2)
        return place_box(model, yaw, cx, cy)
    if item.placement == 'wall_hung':
        p = propose_wall_hung(model, inside, rng)
        if p:
            p.z = rng.uniform(*item.heights) - model.size[2] / 2
        return p
    if item.placement == 'ceiling':
        yaw = rng.choice((0.0, math.pi / 2))
        cx, cy = (x0 + x1) / 2 + rng.uniform(-0.3, 0.3), (y0 + y1) / 2 + rng.uniform(-0.3, 0.3)
        p = place_box(model, yaw, cx, cy)
        p.z = WALL_HEIGHT - model.size[2]
        return p
    if item.placement == 'on':
        parents = [p for p in placed if p.model == item.parent]
        if not parents:
            return None
        parent = rng.choice(parents)
        if model.back and parent.model.back:  # face the same way as what it stands on, like a TV on its stand
            bx, by = SIDE_DIRECTIONS[parent.model.back]
            yaw = yaw_for_back(model, turn(bx, by, parent.yaw))
        else:
            yaw = rng.choice((0.0, math.pi / 2, math.pi, 3 * math.pi / 2))
        w, d = footprint(model, yaw)
        px0, py0, px1, py1 = parent.rect
        m = -ON_OVERHANG
        if w + 2 * m > px1 - px0 or d + 2 * m > py1 - py0:
            return None
        p = place_box(model, yaw, rng.uniform(px0 + m + w / 2, px1 - m - w / 2), rng.uniform(py0 + m + d / 2, py1 - m - d / 2))
        p.z, p.on = parent.z + parent.model.top, parent
        return p
    if item.placement == 'centre':
        yaw = rng.choice((0.0, math.pi / 2))
        w, d = footprint(model, yaw)
        m = CENTRE_CLEARANCE
        if w + 2 * m > x1 - x0 or d + 2 * m > y1 - y0:
            return None
        return place_box(model, yaw, rng.uniform(x0 + m + w / 2, x1 - m - w / 2),
                         rng.uniform(y0 + m + d / 2, y1 - m - d / 2))
    parents = [p for p in placed if p.model == item.parent]
    if not parents:
        return None
    parent = rng.choice(parents)
    if parent.model.back:
        bx, by = SIDE_DIRECTIONS[parent.model.back]
        direction = turn(-bx, -by, parent.yaw)  # the parent's front
    else:
        direction = rng.choice(list(SIDE_DIRECTIONS.values()))
    yaw = yaw_for_back(model, direction)  # back away from the parent, so it faces it
    w, d = footprint(model, yaw)
    px0, py0, px1, py1 = parent.rect
    if direction[0]:
        cx = (px1 + FRONT_GAP + w / 2) if direction[0] > 0 else (px0 - FRONT_GAP - w / 2)
        cy = rng.uniform(min(py0 + d / 2, (py0 + py1) / 2), max(py1 - d / 2, (py0 + py1) / 2))
    else:
        cy = (py1 + FRONT_GAP + d / 2) if direction[1] > 0 else (py0 - FRONT_GAP - d / 2)
        cx = rng.uniform(min(px0 + w / 2, (px0 + px1) / 2), max(px1 - w / 2, (px0 + px1) / 2))
    return place_box(model, yaw, cx, cy)


def propose_wall_hung(model, inside, rng):
    """A position flat against a random wall, with the model's back to it; the height is set by the caller."""
    x0, y0, x1, y1 = inside
    direction = rng.choice(list(SIDE_DIRECTIONS.values()))
    yaw = yaw_for_back(model, direction)
    w, d = footprint(model, yaw)
    if w > x1 - x0 or d > y1 - y0:
        return None
    if direction[0]:
        cx = x1 - w / 2 if direction[0] > 0 else x0 + w / 2
        cy = rng.uniform(y0 + d / 2, y1 - d / 2)
    else:
        cy = y1 - d / 2 if direction[1] > 0 else y0 + d / 2
        cx = rng.uniform(x0 + w / 2, x1 - w / 2)
    return place_box(model, yaw, cx, cy)


def overlaps(a, b, gap=0.0):
    return a[0] < b[2] + gap and b[0] < a[2] + gap and a[1] < b[3] + gap and b[1] < a[3] + gap


def door_zones(doors):
    """Floor areas in front of each doorway, on both sides, that furniture must keep clear."""
    zones = []
    for door in doors:
        half = DOOR_WIDTH / 2 + 0.1
        if door.axis == 'x':
            zones.append((door.coord - DOOR_CLEARANCE, door.centre - half, door.coord + DOOR_CLEARANCE, door.centre + half))
        else:
            zones.append((door.centre - half, door.coord - DOOR_CLEARANCE, door.centre + half, door.coord + DOOR_CLEARANCE))
    return zones


def clashes(p, q):
    """True if two placed items are closer than ITEM_GAP, where they are at the same height."""
    return p.on is not q and q.on is not p and p.z < q.top and q.z < p.top and overlaps(p.rect, q.rect, ITEM_GAP)


def place_one(item, inside, placed, zones, rng):
    """Try item's model, then each alternative, PLACEMENT_ATTEMPTS times; return the placement or None.

    Items on something else, or hanging from the ceiling, may be above a doorway area; everything else
    keeps out of them, including pictures, so nothing hangs beside a door.
    """
    tries = 0
    for model in (item.model,) + item.alternatives:
        for _ in range(PLACEMENT_ATTEMPTS):
            tries += 1
            p = propose(item, model, inside, placed, rng)
            if (p and inside[0] - EPS <= p.rect[0] and inside[1] - EPS <= p.rect[1]
                    and p.rect[2] <= inside[2] + EPS and p.rect[3] <= inside[3] + EPS
                    and not any(clashes(p, q) for q in placed)
                    and (item.placement in ('on', 'ceiling') or not any(overlaps(p.rect, z) for z in zones))):
                p.placement, p.tries = item.placement, tries
                return p
    return None


def furnish(room, kind, zones, rng, props=True):
    """Place the catalogue furniture for kind in room; None if a required item does not fit.

    Without props, only the original furniture is placed, drawing the same random numbers as before props existed.
    """
    t = WALL_THICKNESS / 2
    inside = (room.x + t, room.y + t, room.x + room.w - t, room.y + room.h - t)
    placed = []
    for item in CATALOGUE[kind]:
        if not props and item.model not in FURNITURE:
            continue
        if not item.required and rng.random() >= item.chance:
            continue
        wanted = rng.randint(item.min_count, item.max_count)
        done = 0
        for _ in range(wanted):
            p = place_one(item, inside, placed, zones, rng)
            if p is None:
                break  # no room for another of this item
            placed.append(p)
            done += 1
        if item.required and done < item.min_count:
            return None
    return placed


def furnish_rooms(rooms, types, doors, rng, props=True):
    """Furnish every room, in place changing the type of any room whose required furniture won't fit.

    A room that fails tries other types that keep the door rules (cupboards and bathrooms need exactly
    one door) and the type limits. Afterwards any missing must-have type (kitchen, living room,
    bathroom, bedroom) is moved to another room that can take it, if one exists.
    Returns (furniture per room, list of messages about type changes).
    """
    zones = door_zones(doors)
    door_count = door_counts(rooms, doors)
    notes = []

    def allowed(i, kind):
        if kind == CORRIDOR or (kind in LEAF_TYPES and door_count[i] != 1):
            return False
        return not (kind in (KITCHEN, DINING_ROOM) and kind in types)

    furniture = []
    for i, room in enumerate(rooms):
        items = furnish(room, types[i], zones, rng, props)
        if items is None:
            for kind in (BEDROOM, LIVING_ROOM, DINING_ROOM, BATHROOM, CUPBOARD):
                if kind != types[i] and allowed(i, kind):
                    items = furnish(room, kind, zones, rng, props)
                    if items is not None:
                        notes.append(f'room_{i}: {types[i]} furniture did not fit, now a {kind}')
                        trace('type', room=i, kind=kind, why=f'{types[i]} furniture did not fit')
                        types[i] = kind
                        break
            else:
                notes.append(f'room_{i}: no furniture fits, left empty as a {types[i]}')
                items = []
        furniture.append(items)

    for kind in (KITCHEN, LIVING_ROOM, BATHROOM, BEDROOM):
        if kind in types:
            continue
        spare = [i for i, k in enumerate(types) if k in GENERAL_TYPES and types.count(k) > 1 and allowed(i, kind)]
        for i in spare:
            items = furnish(rooms[i], kind, zones, rng, props)
            if items is not None:
                notes.append(f'room_{i}: {types[i]} changed to {kind} so the map has one')
                trace('type', room=i, kind=kind, why=f'the map needs a {kind}')
                types[i], furniture[i] = kind, items
                break
        else:
            notes.append(f'no room can take a {kind}')
    return furniture, notes


def sub(parent, tag, text=None, **attrs):
    element = ET.SubElement(parent, tag, attrs)
    if text is not None:
        element.text = text
    return element


def static_model(world, name, boxes, colour):
    """Append a static model made of boxes, each given as (centre, size) in world coordinates."""
    model = sub(world, 'model', name=name)
    sub(model, 'static', 'true')
    link = sub(model, 'link', name='link')
    for k, (centre, size) in enumerate(boxes):
        for tag, short in (('collision', 'c'), ('visual', 'v')):
            part = sub(link, tag, name=f'{short}{k}')
            sub(part, 'pose', ' '.join(f'{v:.3f}' for v in centre) + ' 0 0 0')
            sub(sub(sub(part, 'geometry'), 'box'), 'size', ' '.join(f'{v:.3f}' for v in size))
            if tag == 'visual':
                material = sub(part, 'material')
                sub(material, 'ambient', colour)
                sub(material, 'diffuse', colour)


def visual_model(world, name, boxes):
    """Append a static model of coloured boxes with no collision and no shadows, for decoration."""
    model = sub(world, 'model', name=name)
    sub(model, 'static', 'true')
    link = sub(model, 'link', name='link')
    for k, (centre, size, colour) in enumerate(boxes):
        visual = sub(link, 'visual', name=f'v{k}')
        sub(visual, 'pose', ' '.join(f'{v:.4f}' for v in centre) + ' 0 0 0')
        sub(visual, 'cast_shadows', 'false')
        sub(sub(sub(visual, 'geometry'), 'box'), 'size', ' '.join(f'{v:.4f}' for v in size))
        material = sub(visual, 'material')
        sub(material, 'ambient', colour_text(colour))
        sub(material, 'diffuse', colour_text(colour))


def wall_boxes(wall, doors):
    """Split a wall into solid boxes, leaving a doorway with a lintel above for each door on it."""
    vertical = abs(wall.x0 - wall.x1) < EPS
    axis, coord = ('x', wall.x0) if vertical else ('y', wall.y0)
    s0, s1 = sorted((wall.y0, wall.y1) if vertical else (wall.x0, wall.x1))
    centres = sorted(d.centre for d in doors
                     if d.axis == axis and abs(d.coord - coord) < EPS and s0 < d.centre < s1)
    pieces, start = [], s0  # (along start, along end, bottom, top)
    for centre in centres:
        lo, hi = centre - DOOR_WIDTH / 2, centre + DOOR_WIDTH / 2
        pieces += [(start, lo, 0.0, WALL_HEIGHT), (lo, hi, DOOR_HEIGHT, WALL_HEIGHT)]
        start = hi
    pieces.append((start, s1, 0.0, WALL_HEIGHT))
    boxes = []
    for a, b, bottom, top in pieces:
        mid, z = (a + b) / 2, (bottom + top) / 2
        if vertical:
            boxes.append(((coord, mid, z), (WALL_THICKNESS, b - a, top - bottom)))
        else:
            boxes.append(((mid, coord, z), (b - a, WALL_THICKNESS, top - bottom)))
    return boxes


def colour_text(rgb):
    return ' '.join(f'{v:.3f}' for v in rgb) + ' 1'


def paint_boxes(room, doors, colour):
    """Thin coloured panels over each inside face of the room's walls, leaving the doorways open."""
    sides = [((room.x, room.y), (room.x + room.w, room.y), (0, 1)), ((room.x, room.y + room.h), (room.x + room.w, room.y + room.h), (0, -1)),
             ((room.x, room.y), (room.x, room.y + room.h), (1, 0)), ((room.x + room.w, room.y), (room.x + room.w, room.y + room.h), (-1, 0))]
    boxes = []
    for (x0, y0), (x1, y1), (nx, ny) in sides:
        offset = WALL_THICKNESS / 2 + PAINT_LAYER / 2
        for (cx, cy, cz), (w, d, h) in wall_boxes(Wall('', x0, y0, x1, y1, ''), doors):
            size = (PAINT_LAYER, d, h) if nx else (w, PAINT_LAYER, h)
            boxes.append(((cx + nx * offset, cy + ny * offset, cz), size, colour))
    return boxes


def floor_rug(room, rng, width, depth, along_long_side=False):
    """A two-tone rug near the middle of the room, or None if the room is too small for it."""
    t = WALL_THICKNESS / 2 + 0.3
    if along_long_side and room.h > room.w:
        width, depth = depth, width
    width, depth = min(width, room.w - 2 * t), min(depth, room.h - 2 * t)
    if width < 0.6 or depth < 0.4:
        return None
    cx = room.x + room.w / 2 + rng.uniform(-0.25, 0.25) * (room.w - 2 * t - width)
    cy = room.y + room.h / 2 + rng.uniform(-0.25, 0.25) * (room.h - 2 * t - depth)
    return rug_boxes(cx, cy, width, depth, rng)


def rug_boxes(cx, cy, width, depth, rng):
    outer, inner = rng.sample(TEXTILES, 2)
    z = FLOOR_LAYER
    border = min(0.1, width / 6, depth / 6)
    return [((cx, cy, z + 0.003), (width, depth, 0.006), outer),
            ((cx, cy, z + 0.007), (width - 2 * border, depth - 2 * border, 0.002), inner)]


def free_mat(room, items, rng, width, depth):
    """A mat on floor not covered by furniture, or None if there is no space."""
    t = WALL_THICKNESS / 2 + 0.1
    for _ in range(PLACEMENT_ATTEMPTS):
        w, d = (width, depth) if rng.random() < 0.5 else (depth, width)
        if w > room.w - 2 * t or d > room.h - 2 * t:
            continue
        cx = rng.uniform(room.x + t + w / 2, room.x + room.w - t - w / 2)
        cy = rng.uniform(room.y + t + d / 2, room.y + room.h - t - d / 2)
        rect = (cx - w / 2, cy - d / 2, cx + w / 2, cy + d / 2)
        if not any(p.z < 0.05 and overlaps(rect, p.rect) for p in items):
            return rug_boxes(cx, cy, w, d, rng)
    return None


def poster_boxes(p, rng):
    """An abstract poster: a frame, a background and a few coloured blocks, each layer a little further from the wall."""
    w, _, h = p.model.size
    bx, by = SIDE_DIRECTIONS['+y']
    back = turn(bx, by, p.yaw)  # towards the wall
    nx, ny = -back[0], -back[1]  # out of the wall
    ax, ay = -ny, nx  # along the wall
    cx, cy = (p.rect[0] + p.rect[2]) / 2, (p.rect[1] + p.rect[3]) / 2
    fx, fy = cx + back[0] * p.model.size[1] / 2, cy + back[1] * p.model.size[1] / 2  # the wall face
    zc = p.z + h / 2

    def layer(u, v, lw, lh, depth, out, colour):
        x, y = fx + nx * (PAINT_LAYER + out) + ax * u, fy + ny * (PAINT_LAYER + out) + ay * u
        size = (depth, lw, lh) if nx else (lw, depth, lh)
        return ((x, y, zc + v), size, colour)

    colours = rng.sample(POSTER_COLOURS, 4)
    boxes = [layer(0, 0, w, h, 0.006, 0.003, rng.choice(FRAME_COLOURS)),
             layer(0, 0, w - 0.04, h - 0.04, 0.003, 0.0075, colours[0])]
    for colour in colours[1:rng.randint(2, 4)]:
        bw, bh = rng.uniform(0.1, 0.6) * (w - 0.06), rng.uniform(0.1, 0.6) * (h - 0.06)
        u = rng.uniform(-(w - 0.06 - bw) / 2, (w - 0.06 - bw) / 2)
        v = rng.uniform(-(h - 0.06 - bh) / 2, (h - 0.06 - bh) / 2)
        boxes.append(layer(u, v, bw, bh, 0.002, 0.0100, colour))
    return boxes


def decorate(rooms, types, doors, furniture, rng, colour_rooms=False):
    """Paint, floors, rugs, mats and posters for every room. They are visual only and block nothing.

    Posters keep clear of furniture, other wall items and doorways, as pictures do.
    """
    zones = door_zones(doors)
    decor = []
    t = WALL_THICKNESS / 2
    for i, (room, kind, items) in enumerate(zip(rooms, types, furniture)):
        floor = rng.choice(FLOOR_PALETTES[kind])
        if colour_rooms:
            floor = ROOM_COLOURS_RGB[kind]  # after the draw, so tinting changes nothing else
        decor.append(Decor(f'room_{i}_floor', [((room.x + room.w / 2, room.y + room.h / 2, FLOOR_LAYER / 2),
                                                (room.w, room.h, FLOOR_LAYER), floor)]))
        decor.append(Decor(f'room_{i}_paint', paint_boxes(room, doors, rng.choice(WALL_PALETTES[kind]))))
        boxes = None
        if rng.random() < DECOR_CHANCES['rug'].get(kind, 0):
            boxes = floor_rug(room, rng, rng.uniform(1.4, 2.6), rng.uniform(0.9, 1.7))
        elif rng.random() < DECOR_CHANCES['runner'].get(kind, 0):
            boxes = floor_rug(room, rng, max(room.w, room.h) * rng.uniform(0.4, 0.7), 0.7, along_long_side=True)
        elif rng.random() < DECOR_CHANCES['mat'].get(kind, 0):
            boxes = free_mat(room, items, rng, rng.uniform(0.7, 1.0), rng.uniform(0.45, 0.6))
        if boxes:
            decor.append(Decor(f'room_{i}_rug', boxes))
        if kind == BEDROOM:
            inside = (room.x + t, room.y + t, room.x + room.w - t, room.y + room.h - t)
            posters = []
            for k in range(rng.randint(*POSTERS)):
                if rng.random() >= POSTER_CHANCE:
                    continue
                w, h = rng.uniform(0.35, 0.6), rng.uniform(0.5, 0.85)
                if rng.random() < 0.3:
                    w, h = h, w  # landscape
                model = Model('Poster', 0, (w, 0.02, h), (0.0, 0.0), '+y')
                for _ in range(PLACEMENT_ATTEMPTS):
                    p = propose_wall_hung(model, inside, rng)
                    if p is None:
                        continue
                    p.z = rng.uniform(*PICTURE_HEIGHTS) - h / 2
                    if (not any(clashes(p, q) for q in items + posters)
                            and not any(overlaps(p.rect, z) for z in zones)):
                        posters.append(p)
                        decor.append(Decor(f'room_{i}_poster_{k}', poster_boxes(p, rng)))
                        break
    return decor


def posed_target(cx, cy, bottom, yaw, pitch):
    """The target turned by pitch (about y) then yaw, with its bounding box centred on (cx, cy) and resting at bottom."""
    w, d, h = TARGET.size
    ox, oy = TARGET.centre
    cp, sp, cyaw, syaw = math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw)
    corners = []
    for x in (ox - w / 2, ox + w / 2):
        for y in (oy - d / 2, oy + d / 2):
            for z in (TARGET.base, TARGET.base + h):
                x1, z1 = cp * x + sp * z, -sp * x + cp * z  # pitch about y
                corners.append((cyaw * x1 - syaw * y, syaw * x1 + cyaw * y, z1))  # then yaw about z
    lo = [min(c[k] for c in corners) for k in range(3)]
    hi = [max(c[k] for c in corners) for k in range(3)]
    x, y = cx - (lo[0] + hi[0]) / 2, cy - (lo[1] + hi[1]) / 2
    rect = (cx - (hi[0] - lo[0]) / 2, cy - (hi[1] - lo[1]) / 2, cx + (hi[0] - lo[0]) / 2, cy + (hi[1] - lo[1]) / 2)
    return Placed(TARGET, x, y, yaw, rect, bottom, pitch=pitch, height=hi[2] - lo[2], origin_z=bottom - lo[2])


def rotate(v, roll, pitch, yaw):
    """v turned by roll about x, then pitch about y, then yaw about z, as an SDF pose turns it."""
    x, y, z = v
    cr, sr, cp, sp, cy, sy = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw)
    y, z = cr * y - sr * z, sr * y + cr * z
    x, z = cp * x + sp * z, -sp * x + cp * z
    return cy * x - sy * y, sy * x + cy * y, z


def target_at(x, y, z, roll, pitch, yaw):
    """The target with its model origin at (x, y, z), turned by roll, pitch and yaw."""
    w, d, h = TARGET.size
    ox, oy = TARGET.centre
    corners = [rotate((cx, cy, cz), roll, pitch, yaw) for cx in (ox - w / 2, ox + w / 2) for cy in (oy - d / 2, oy + d / 2)
               for cz in (TARGET.base, TARGET.base + h)]
    lo = [min(c[k] for c in corners) for k in range(3)]
    hi = [max(c[k] for c in corners) for k in range(3)]
    return Placed(TARGET, x, y, yaw, (x + lo[0], y + lo[1], x + hi[0], y + hi[1]), z + lo[2], pitch=pitch,
                  height=hi[2] - lo[2], origin_z=z, roll=roll)


def place_targets(rooms, furniture, doors, start_room, rng, s):
    """Place the search targets, never in the drones' start room, as hidden as s.target_difficulty says.

    Rooms are visited in a random order. The first min_targets rooms that can take one each get a target, and
    every room after that has extra_target_chance of getting one too, so bigger maps tend to have more. Only if
    there are too few rooms for the minimum does a room get a second target.

    easy: anywhere on free floor at a random angle, kept out of furniture and other targets (with ITEM_GAP) and
    out of doorway areas. medium: the same rules, but MEDIUM_CANDIDATES spots are compared and ones close to
    furniture are much more likely. hard: inside or under a piece of furniture with a hiding spot (rooms with
    one are visited first), otherwise as medium.
    With chance group_chance, the first room in the order that is at least GROUP_MIN_AREA also gets a group of 2 to 4
    targets (GROUP_SIZE, fewer if they don't fit). They count towards min_targets, and that room gets no more.
    Returns a list of (room index, Placed). Raises ValueError if min_targets cannot be met.
    """
    if s.target_difficulty not in TARGET_DIFFICULTIES:
        raise ValueError(f'target_difficulty must be one of {", ".join(TARGET_DIFFICULTIES)}')
    zones = door_zones(doors)
    w, d = TARGET.size[:2]
    radius = math.hypot(w / 2, d / 2)  # covers the figure at any angle
    m = WALL_THICKNESS / 2 + radius + WALL_GAP
    targets = []

    def nearby(i):
        return [p for p in furniture[i] + [p for r, p in targets if r == i] if p.z < TARGET.size[2]]

    def free_spot(i):
        room = rooms[i]
        cx, cy = rng.uniform(room.x + m, room.x + room.w - m), rng.uniform(room.y + m, room.y + room.h - m)
        if (all(distance_to_rect(cx, cy, p.rect) >= radius + ITEM_GAP for p in nearby(i))
                and all(distance_to_rect(cx, cy, z) >= radius for z in zones)):
            return cx, cy
        return None

    def upright(i, cx, cy):
        yaw = rng.uniform(0, 2 * math.pi)
        ox, oy = TARGET.centre
        c, s_ = math.cos(yaw), math.sin(yaw)
        x, y = cx - (c * ox - s_ * oy), cy - (s_ * ox + c * oy)
        targets.append((i, Placed(TARGET, x, y, yaw, (cx - radius, cy - radius, cx + radius, cy + radius))))
        return True

    def place_easy(i):
        for _ in range(PLACEMENT_ATTEMPTS):
            spot = free_spot(i)
            if spot:
                return upright(i, *spot)
        return False

    def place_medium(i):
        spots = [spot for spot in (free_spot(i) for _ in range(MEDIUM_CANDIDATES)) if spot]
        if not spots:
            return False
        floor_items = [p for p in furniture[i] if p.z < TARGET.size[2]]
        if not floor_items:
            return upright(i, *rng.choice(spots))
        gaps = [min(distance_to_rect(x, y, p.rect) for p in floor_items) - radius for x, y in spots]
        weights = [math.exp(-(gap - min(gaps)) / MEDIUM_FALLOFF) for gap in gaps]
        return upright(i, *rng.choices(spots, weights)[0])

    def hosts(i):
        return [p for p in furniture[i] if spots_for(p.model)]

    def placed_spot(host, spot):
        """The target at a hand-placed spot in host, moved by the spot's jitter."""
        x, y, z, roll, pitch, yaw = spot.pose
        x += rng.uniform(-spot.jitter_xy, spot.jitter_xy) if spot.jitter_xy else 0.0
        y += rng.uniform(-spot.jitter_xy, spot.jitter_xy) if spot.jitter_xy else 0.0
        z += rng.uniform(-spot.jitter_z, spot.jitter_z) if spot.jitter_z else 0.0
        yaw += rng.uniform(-spot.jitter_yaw, spot.jitter_yaw) if spot.jitter_yaw else 0.0
        wx, wy, wz = rotate((x, y, z), 0.0, 0.0, host.yaw)
        return target_at(host.x + wx, host.y + wy, host.z - host.model.base + wz, roll, pitch, host.yaw + yaw)

    def place_hidden(i):
        options = hosts(i)
        for _ in range(HIDE_ATTEMPTS if options else 0):
            host = rng.choice(options)
            spot = rng.choice(spots_for(host.model))
            if isinstance(spot, PlacedSpot):
                p = placed_spot(host, spot)
                cx, cy = (p.rect[0] + p.rect[2]) / 2, (p.rect[1] + p.rect[3]) / 2
                if any(distance_to_rect(cx, cy, q.rect) < radius + ITEM_GAP for r, q in targets if r == i):
                    continue
                view = spot.view
                if view == 'front' and host.model.back is None:
                    view = 'open'
                if view == 'front':
                    bx, by = SIDE_DIRECTIONS[host.model.back]
                    fx, fy = turn(-bx, -by, host.yaw)
                    p.view = ('front', host.x, host.y, fx, fy)
                elif view == 'above':
                    p.view = ('above', host.top, -1.0, host.top)  # (rule, camera above, hidden below, rim)
                else:
                    p.view = ('open',)
                p.on, p.hiding = host, 'placed'
                targets.append((i, p))
                return True
            lx, ly = rng.uniform(*spot.x), rng.uniform(*spot.y)
            c, s_ = math.cos(host.yaw), math.sin(host.yaw)
            cx, cy = host.x + c * lx - s_ * ly, host.y + s_ * lx + c * ly
            if spot.pose == 'lie':
                yaw = host.yaw + rng.choice((0.0, math.pi))
                p = posed_target(cx, cy, host.z + rng.choice(spot.z), yaw, rng.choice((math.pi / 2, -math.pi / 2)))
            else:
                bottom = host.z + spot.z[0]
                if spot.pose == 'poke':
                    bottom += rng.uniform(*POKE_OUT) - TARGET.size[2]
                p = posed_target(cx, cy, bottom, rng.uniform(0, 2 * math.pi), 0.0)
            if any(distance_to_rect(cx, cy, q.rect) < radius + ITEM_GAP for r, q in targets if r == i):
                continue
            if spot.view[0] == 'front':
                bx, by = SIDE_DIRECTIONS[host.model.back]
                fx, fy = turn(-bx, -by, host.yaw)
                p.view = ('front', host.x, host.y, fx, fy)
            else:
                p.view = spot.view
            p.on, p.hiding = host, spot.pose
            targets.append((i, p))
            return True
        return place_medium(i)

    place = {'easy': place_easy, 'medium': place_medium, 'hard': place_hidden}[s.target_difficulty]
    order = [i for i in range(len(rooms)) if i != start_room]
    rng.shuffle(order)
    if s.target_difficulty == 'hard':
        order.sort(key=lambda i: not hosts(i))  # rooms with somewhere to hide come first, still in random order
    if s.group_chance > 0 and rng.random() < s.group_chance:  # no draw at 0, so older worlds stay the same
        big = [i for i in order if rooms[i].w * rooms[i].h >= GROUP_MIN_AREA]
        if big:
            for _ in range(rng.randint(*GROUP_SIZE)):
                place(big[0])
            order.remove(big[0])
    for i in order:
        if len(targets) < s.min_targets or rng.random() < s.extra_target_chance:
            place(i)
    for i in order * s.min_targets:  # too few rooms: share them
        if len(targets) >= s.min_targets:
            break
        place(i)
    if len(targets) < s.min_targets:
        raise ValueError(f'only room for {len(targets)} targets outside the start room, need {s.min_targets}')
    return sorted(targets, key=lambda t: t[0])


def distance_to_rect(x, y, rect):
    return math.hypot(max(rect[0] - x, 0.0, x - rect[2]), max(rect[1] - y, 0.0, y - rect[3]))


def free_run(x, y, yaw, obstacles):
    """How far a drone at (x, y) can fly along yaw before touching an obstacle rect."""
    dx, dy = math.cos(yaw), math.sin(yaw)
    best = math.inf
    for x0, y0, x1, y1 in obstacles:
        x0, y0, x1, y1 = x0 - DRONE_RADIUS, y0 - DRONE_RADIUS, x1 + DRONE_RADIUS, y1 + DRONE_RADIUS
        near, far = 0.0, math.inf
        for start, step, lo, hi in ((x, dx, x0, x1), (y, dy, y0, y1)):
            if abs(step) < EPS:
                if not lo <= start <= hi:
                    near, far = 1.0, 0.0  # travelling parallel to this rect and outside it
            else:
                a, b = sorted(((lo - start) / step, (hi - start) / step))
                near, far = max(near, a), min(far, b)
        if near <= far:
            best = min(best, near)
    return best


def open_spots(room, items, zones):
    """Grid points in room that are clear of its walls and furniture and out of every doorway."""
    t = WALL_THICKNESS / 2 + SPAWN_CLEARANCE
    spots = []
    for ix in range(int((room.w - 2 * t) / SPAWN_GRID) + 1):
        for iy in range(int((room.h - 2 * t) / SPAWN_GRID) + 1):
            x, y = room.x + t + ix * SPAWN_GRID, room.y + t + iy * SPAWN_GRID
            if (all(distance_to_rect(x, y, p.rect) >= SPAWN_CLEARANCE for p in items)
                    and all(distance_to_rect(x, y, z) >= DRONE_RADIUS for z in zones)):
                spots.append((x, y))
    return spots


def choose_spawns(rooms, types, walls, doors, furniture, rng):
    """Pick a start pose for every drone, all in one open room so they begin the search together.

    Rooms with more open floor are more likely, and corridors are used only if no open room has
    space. Each drone faces whichever of 8 directions has the longest clear run, which must be
    at least SPAWN_MIN_RUN. Doorways do not block the run, so a drone may face out through one.
    Raises ValueError if no room can take all the drones, so the layout can be rejected.
    """
    zones = door_zones(doors)
    low = [[p for p in items if p.z < SPAWN_IGNORE_ABOVE] for items in furniture]
    obstacles = [p.rect for items in low for p in items]
    for wall in walls:
        for (cx, cy, cz), (w, d, _) in wall_boxes(wall, doors):
            if cz < DOOR_HEIGHT:  # solid wall, not the lintel above a door
                obstacles.append((cx - w / 2, cy - d / 2, cx + w / 2, cy + d / 2))
    headings = [k * math.pi / 4 for k in range(8)]
    for allowed_types in (SPAWN_ROOM_TYPES, (CORRIDOR,)):
        spots = {i: open_spots(rooms[i], low[i], zones) for i, kind in enumerate(types) if kind in allowed_types}
        remaining = [i for i in spots if len(spots[i]) >= SPAWN_COUNT]
        while remaining:
            i = rng.choices(remaining, [len(spots[r]) for r in remaining])[0]
            for _ in range(PLACEMENT_ATTEMPTS):
                chosen = []
                for x, y in rng.sample(spots[i], len(spots[i])):
                    if all(math.hypot(x - a, y - b) >= SPAWN_SPACING for a, b in chosen):
                        chosen.append((x, y))
                        if len(chosen) == SPAWN_COUNT:
                            break
                if len(chosen) < SPAWN_COUNT:
                    continue
                spawns = []
                for x, y in chosen:
                    others = [(a - DRONE_RADIUS, b - DRONE_RADIUS, a + DRONE_RADIUS, b + DRONE_RADIUS)
                              for a, b in chosen if (a, b) != (x, y)]
                    yaw = max(headings, key=lambda h: free_run(x, y, h, obstacles + others))
                    if free_run(x, y, yaw, obstacles + others) >= SPAWN_MIN_RUN:
                        spawns.append(Spawn(x, y, yaw, i))
                if len(spawns) == SPAWN_COUNT:
                    return spawns
            remaining.remove(i)
    raise ValueError(f'no room has space to start {SPAWN_COUNT} drones')


def placed_model(world, name, p):
    """Append a placed model: an include for a Fuel model, or for a local mesh a static model with a box to bump into.

    The world file points to a local mesh by its full path on the machine that generated it.
    """
    m = p.model
    origin_z = p.origin_z if p.origin_z is not None else p.z - m.base
    pose = f'{p.x:.3f} {p.y:.3f} {origin_z:.3f} {p.roll:.4f} {p.pitch:.4f} {p.yaw:.4f}'
    if m.path is None:
        include = sub(world, 'include')
        sub(include, 'uri', m.uri)
        sub(include, 'name', name)
        sub(include, 'pose', pose)
        sub(include, 'static', 'true')
        return
    model = sub(world, 'model', name=name)
    sub(model, 'static', 'true')
    sub(model, 'pose', pose)
    link = sub(model, 'link', name='link')
    visual = sub(link, 'visual', name='visual')
    sub(visual, 'pose', f'0 0 0 {m.roll:.6f} 0 0')
    mesh = sub(sub(visual, 'geometry'), 'mesh')
    sub(mesh, 'uri', str(ROOT / m.path))
    if m.scale != 1:
        sub(mesh, 'scale', f'{m.scale} {m.scale} {m.scale}')
    collision = sub(link, 'collision', name='collision')
    w, d, h = m.size
    sub(collision, 'pose', f'{m.centre[0]:.3f} {m.centre[1]:.3f} {m.base + h / 2:.3f} 0 0 0')
    sub(sub(sub(collision, 'geometry'), 'box'), 'size', f'{w:.3f} {d:.3f} {h:.3f}')


def ceiling_model(world, s):
    """Append a ceiling that drones and their sensors meet but that can be seen through from above.

    The visual is a plane facing down. Gazebo draws a plane from its front only, so cameras and
    lidar inside the building see it while the GUI's view from above looks straight through. It
    casts no shadow, so the sun still lights the rooms. A thin box gives it collision.
    """
    model = sub(world, 'model', name='ceiling')
    sub(model, 'static', 'true')
    link = sub(model, 'link', name='link')
    w, d = s.width + WALL_THICKNESS, s.depth + WALL_THICKNESS
    collision = sub(link, 'collision', name='c')
    sub(collision, 'pose', f'0 0 {WALL_HEIGHT + FLOOR_THICKNESS / 2:.3f} 0 0 0')
    sub(sub(sub(collision, 'geometry'), 'box'), 'size', f'{w:.3f} {d:.3f} {FLOOR_THICKNESS:.3f}')
    visual = sub(link, 'visual', name='underside')
    sub(visual, 'pose', f'0 0 {WALL_HEIGHT:.3f} 0 0 0')
    sub(visual, 'cast_shadows', 'false')
    plane = sub(sub(visual, 'geometry'), 'plane')
    sub(plane, 'normal', '0 0 -1')
    sub(plane, 'size', f'{w:.3f} {d:.3f}')
    material = sub(visual, 'material')
    sub(material, 'ambient', CEILING_COLOUR)
    sub(material, 'diffuse', CEILING_COLOUR)


def build_sdf(rooms, types, walls, doors, furniture, targets, spawns, decor, s, world_name):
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
    static_model(world, 'floor', [((0.0, 0.0, -FLOOR_THICKNESS / 2),
                                   (s.width + WALL_THICKNESS, s.depth + WALL_THICKNESS, FLOOR_THICKNESS))],
                 FLOOR_COLOUR)
    for item in decor:
        visual_model(world, item.name, item.boxes)
    for wall in walls:
        static_model(world, wall.name, wall_boxes(wall, doors), wall.colour)
    ceiling_model(world, s)
    for i, items in enumerate(furniture):
        for k, p in enumerate(items):
            placed_model(world, f'room_{i}_{p.model.name.lower().replace(" ", "_")}_{k}', p)
    for k, (_, p) in enumerate(targets):
        placed_model(world, f'target_{k}', p)
    # Named frames add nothing to the simulation; start.py reads them to place the drones.
    for k, spawn in enumerate(spawns):
        frame = sub(world, 'frame', name=f'drone_spawn_{k}')
        sub(frame, 'pose', f'{spawn.x:.3f} {spawn.y:.3f} {SPAWN_HEIGHT} 0 0 {spawn.yaw:.4f}')
    ET.indent(sdf, space='  ')
    return ET.ElementTree(sdf)


def generate(seed, s, colour_rooms=False):
    """Return (rooms, types, walls, doors, furniture, targets, spawns, decor, notes) for the seed.

    targets is a list of (room index, Placed).

    Each stage uses its own seeded random stream, so changing a later stage leaves earlier ones alone.
    """
    trace('stage', name='layout')
    rooms, walls = generate_layout(seed, s)
    shared = find_shared_walls(rooms)
    trace('stage', name='types')
    types = assign_room_types(rooms, shared, random.Random(f'{seed}:types'), s)
    trace('stage', name='doors')
    doors = plan_doors(rooms, types, shared, random.Random(f'{seed}:doors'), s)
    if s.detail not in DETAIL_LEVELS:
        raise ValueError(f'detail must be one of {", ".join(DETAIL_LEVELS)}')
    trace('stage', name='walls')
    for wall in walls if TRACE is not None else []:
        trace('wall', name=wall.name, line=[wall.x0, wall.y0, wall.x1, wall.y1], outer=wall.colour == OUTER_WALL_COLOUR,
              boxes=[[list(c), list(size)] for c, size in wall_boxes(wall, doors)])
    trace('stage', name='furniture')
    furniture, notes = furnish_rooms(rooms, types, doors, random.Random(f'{seed}:furniture'), s.detail == 'full')
    trace_furniture(furniture)
    # Drones first, so the targets can be kept out of their start room.
    trace('stage', name='spawns')
    spawns = choose_spawns(rooms, types, walls, doors, furniture, random.Random(f'{seed}:spawns'))
    for k, spawn in enumerate(spawns):
        trace('spawn', drone=k, room=spawn.room, x=spawn.x, y=spawn.y, yaw=spawn.yaw)
    trace('stage', name='targets')
    targets = place_targets(rooms, furniture, doors, spawns[0].room, random.Random(f'{seed}:targets'), s)
    for k, (i, p) in enumerate(targets):
        trace('target', target=k, room=i, difficulty=s.target_difficulty, **placed_info(p, f'target_{k}', furniture))
    trace('stage', name='decor')
    decor = []
    if s.detail != 'basic':
        decor = decorate(rooms, types, doors, furniture, random.Random(f'{seed}:decor'), colour_rooms)
    elif colour_rooms:
        decor = [Decor(f'room_{i}_floor', [((r.x + r.w / 2, r.y + r.h / 2, FLOOR_LAYER / 2), (r.w, r.h, FLOOR_LAYER),
                                            ROOM_COLOURS_RGB[kind])]) for i, (r, kind) in enumerate(zip(rooms, types))]
    for item in decor if TRACE is not None else []:
        trace('decor', name=item.name, room=int(item.name.split('_')[1]), kind=item.name.split('_')[2],
              boxes=[[list(c), list(size), list(colour)] for c, size, colour in item.boxes])
    return rooms, types, walls, doors, furniture, targets, spawns, decor, notes


def furniture_name(i, k, p):
    """The model name build_sdf gives the k-th piece of furniture in room i."""
    return f'room_{i}_{p.model.name.lower().replace(" ", "_")}_{k}'


def placed_info(p, name, furniture):
    """A placed item for the trace: its pose as the SDF has it, its footprint and what it stands on or hides in."""
    on = next((furniture_name(i, k, q) for i, items in enumerate(furniture) for k, q in enumerate(items) if q is p.on),
              None)
    origin_z = p.origin_z if p.origin_z is not None else p.z - p.model.base
    return {'name': name, 'model': p.model.name, 'pose': [p.x, p.y, origin_z, p.roll, p.pitch, p.yaw],
            'rect': list(p.rect), 'bottom': p.z, 'top': p.top, 'on': on, 'hiding': p.hiding}


def trace_furniture(furniture):
    """One event per piece of furniture or prop, room by room in the order they were placed."""
    if TRACE is None:
        return
    for i, items in enumerate(furniture):
        for k, p in enumerate(items):
            trace('furniture', room=i, prop=p.model not in FURNITURE, placement=p.placement, tries=p.tries,
                  **placed_info(p, furniture_name(i, k, p), furniture))


def model_info(m):
    """How to draw a model: its Fuel link or local mesh, and its measured bounding box."""
    return {'size': list(m.size), 'centre': list(m.centre), 'base': m.base, 'back': m.back, 'top': m.top,
            'fuel': None if m.path else m.uri, 'mesh': m.path, 'roll': m.roll, 'scale': m.scale}


def write_trace(path, seed, s, world):
    """Write the step-by-step record of the world to path as JSON (format in GENERATION_TRACE.md).

    targets_by_difficulty holds the targets this same world gets at each difficulty, for comparing them.
    """
    rooms, types, walls, doors, furniture, targets, spawns, decor, notes = world
    variants = {}
    for difficulty in TARGET_DIFFICULTIES:
        try:
            found = place_targets(rooms, furniture, doors, spawns[0].room, random.Random(f'{seed}:targets'),
                                  replace(s, target_difficulty=difficulty))
        except ValueError:
            continue
        variants[difficulty] = [{'room': i, **placed_info(p, f'target_{k}', furniture)}
                                for k, (i, p) in enumerate(found)]
    used = {p.model for items in furniture for p in items} | {TARGET}
    doc = {
        'generator_version': GENERATOR_VERSION, 'seed': seed, 'settings': asdict(s),
        'building': {'width': s.width, 'depth': s.depth, 'wall_height': WALL_HEIGHT, 'wall_thickness': WALL_THICKNESS,
                     'door_width': DOOR_WIDTH, 'door_height': DOOR_HEIGHT, 'door_clearance': DOOR_CLEARANCE},
        'room_colours': {kind: list(rgb) for kind, rgb in ROOM_COLOURS_RGB.items()},
        'models': {m.name: model_info(m) for m in sorted(used, key=lambda m: m.name)},
        'events': TRACE,
        'final': {'rooms': [{'room': i, 'rect': rect_list(r), 'type': kind} for i, (r, kind) in enumerate(zip(rooms, types))],
                  'doors': [{'rooms': [d.a, d.b], 'axis': d.axis, 'coord': d.coord, 'centre': d.centre} for d in doors],
                  'notes': notes},
        'targets_by_difficulty': variants,
    }
    with open(path, 'w', encoding='utf-8') as f:
        json.dump(doc, f, indent=1)


def main():
    defaults = Settings()
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seed', type=int, default=0)
    parser.add_argument('--width', type=float, default=defaults.width, help='building size along x (m)')
    parser.add_argument('--depth', type=float, default=defaults.depth, help='building size along y (m)')
    parser.add_argument('--min-room', type=float, default=defaults.min_room, help='smallest room side (m)')
    parser.add_argument('--max-room', type=float, default=defaults.max_room,
                        help='rooms larger than this are always split (m)')
    parser.add_argument('--split-chance', type=float, default=defaults.split_chance,
                        help='chance of splitting a room that is already under --max-room (0 to 1)')
    parser.add_argument('--corridor-chance', type=float, default=defaults.corridor_chance,
                        help='chance that a large split becomes a corridor (0 to 1)')
    parser.add_argument('--grid', type=float, default=defaults.grid, help='walls are snapped to this grid (m)')
    parser.add_argument('--cupboard-area', type=float, default=defaults.cupboard_area,
                        help='rooms this size or smaller become cupboards (m^2)')
    parser.add_argument('--extra-door-chance', type=float, default=defaults.extra_door_chance,
                        help='chance of a door on each wall left out of the spanning tree (0 to 1)')
    parser.add_argument('--colour-rooms', action='store_true', help='tint each floor by room type, for checking')
    parser.add_argument('--min-targets', type=int, default=defaults.min_targets,
                        help='fewest search targets a world has')
    parser.add_argument('--extra-target-chance', type=float, default=defaults.extra_target_chance,
                        help='chance of each further room also holding a target, once the minimum is placed (0 to 1)')
    parser.add_argument('--group-chance', type=float, default=defaults.group_chance,
                        help='chance that one room holds a group of 2 to 4 targets (0 to 1)')
    parser.add_argument('--target-difficulty', choices=TARGET_DIFFICULTIES, default=defaults.target_difficulty,
                        help='easy: anywhere on the floor; medium: near furniture; hard: hidden in or under furniture')
    parser.add_argument('--detail', choices=DETAIL_LEVELS, default=defaults.detail,
                        help='basic: furniture only; decorated: also paint, floors, rugs and posters; full: also props')
    parser.add_argument('--no-furniture', action='store_true',
                        help='leave out the furniture (it is downloaded from Gazebo Fuel on first use)')
    parser.add_argument('--hiding-spots', type=Path, default=HIDING_SPOTS_FILE,
                        help='hand-placed hiding spots for hard mode, from hiding_spot_editor.py')
    parser.add_argument('--output', type=Path, default=ROOT / 'generated_world.sdf')
    parser.add_argument('--trace', type=Path,
                        help='also write every generation step to this JSON file, for animating (GENERATION_TRACE.md)')
    args = parser.parse_args()
    if args.hiding_spots != HIDING_SPOTS_FILE:
        if not args.hiding_spots.is_file():
            parser.error(f'no hiding spots file at {args.hiding_spots}')
        use_hiding_spots(args.hiding_spots)
    s = Settings(**{f.name: getattr(args, f.name) for f in fields(Settings)})

    global TRACE
    if args.trace:
        TRACE = []
    world = generate(args.seed, s, args.colour_rooms)
    rooms, types, walls, doors, furniture, targets, spawns, decor, notes = world
    door_count = validate(rooms, types, doors)
    if args.trace:
        write_trace(args.trace, args.seed, s, world)
        print(f'Wrote the generation steps to {args.trace} ({len(TRACE)} events).')
    if args.no_furniture:
        furniture = [[] for _ in rooms]
    tree = build_sdf(rooms, types, walls, doors, furniture, targets, spawns, decor, s, 'generated_world')
    settings_text = ' '.join(f'{k}={v}' for k, v in asdict(s).items())
    with open(args.output, 'w', encoding='utf-8') as f:
        f.write("<?xml version='1.0' encoding='UTF-8'?>\n")
        f.write(f'<!-- generate_world.py v{GENERATOR_VERSION}: seed={args.seed} {settings_text} -->\n')
        tree.write(f, encoding='unicode')
    print(f'Wrote {args.output} with {len(rooms)} rooms, {len(doors)} doors and {len(walls)} walls '
          f'(seed {args.seed}).')
    for i, (room, kind) in enumerate(zip(rooms, types)):
        print(f'  room_{i}: {kind:<12} x={room.x:.1f} y={room.y:.1f} size={room.w:.1f} x {room.h:.1f} m, '
              f'{door_count[i]} door(s), {len(furniture[i])} furniture')
    for k, (i, p) in enumerate(targets):
        where = (f', hidden in the {p.on.model.name}' + (' (placed spot)' if p.hiding == 'placed' else '')
                 if p.on else '')
        print(f'  target_{k}: in room_{i} ({types[i]}) at x={p.x:.2f} y={p.y:.2f}{where}')
    if not targets:
        print('  No target in this world.')
    for k, spawn in enumerate(spawns):
        print(f'  drone_{k}: starts in room_{spawn.room} at x={spawn.x:.2f} y={spawn.y:.2f}, '
              f'facing {math.degrees(spawn.yaw):.0f} degrees')
    for note in notes:
        print(f'Note: {note}')
    if max(s.width, s.depth) > GUI_GRID_SIZE:
        print(f'Note: Gazebo\'s GUI grid is {GUI_GRID_SIZE:.0f} m square, so it will not cover the whole map.')


if __name__ == '__main__':
    main()
