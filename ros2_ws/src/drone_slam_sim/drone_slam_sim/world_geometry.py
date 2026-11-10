"""Single source of truth for the three-room world layout.

Both the world generator (``world_builder.py``) and the mission node
(``mission_node.py``) import this module, so the flight path always matches
the walls in the world file. If you change a number here, regenerate the
world (see README).

Layout (top view). Rooms are hexagons sitting on the corners of an
equilateral triangle and are connected by straight corridors that run along
the triangle edges::

                       room3
                      /     \\
                corridor   corridor
                    /           \\
                room1 --corridor-- room2

Each hexagon has one flat wall facing each neighbour, and that wall has a
doorway in it. Hexagons are used because their walls are 60 degrees apart,
which is exactly the angle between the triangle edges.

Frame: the Gazebo world frame (ENU, z up). room1 is at the origin.
"""

import math

# --- Dimensions [m] ---------------------------------------------------------
ROOM_DISTANCE = 20.0   # centre-to-centre distance (triangle side length)
ROOM_APOTHEM = 4.5     # room centre -> inner face of a wall
WALL_THICKNESS = 0.2
WALL_HEIGHT = 3.0
DOOR_WIDTH = 1.8       # doorway width == inner corridor width

ROOM_CENTERS = {
    'room1': (0.0, 0.0),
    'room2': (ROOM_DISTANCE, 0.0),
    'room3': (ROOM_DISTANCE / 2.0, ROOM_DISTANCE * math.sqrt(3.0) / 2.0),
}

CORRIDORS = (('room1', 'room2'), ('room2', 'room3'), ('room3', 'room1'))

DEFAULT_ROUTE = ('room1', 'room2', 'room3', 'room1')


def direction(src: str, dst: str) -> float:
    """Heading [rad, 0..2pi) from the centre of ``src`` to the centre of ``dst``."""
    (x0, y0), (x1, y1) = ROOM_CENTERS[src], ROOM_CENTERS[dst]
    return math.atan2(y1 - y0, x1 - x0) % (2.0 * math.pi)


def neighbours(room: str) -> list:
    """Rooms that share a corridor with ``room``."""
    out = []
    for a, b in CORRIDORS:
        if a == room:
            out.append(b)
        elif b == room:
            out.append(a)
    return out


def door_point(room: str, towards: str) -> tuple:
    """Centre of the doorway in ``room``'s wall that faces ``towards`` (x, y)."""
    if towards not in neighbours(room):
        raise ValueError(f'{room} and {towards} are not connected by a corridor')
    cx, cy = ROOM_CENTERS[room]
    phi = direction(room, towards)
    r = ROOM_APOTHEM + WALL_THICKNESS / 2.0
    return cx + r * math.cos(phi), cy + r * math.sin(phi)


def polar(room: str, radius: float, angle_deg: float) -> tuple:
    """World (x, y) of a point given in polar coordinates around a room centre."""
    cx, cy = ROOM_CENTERS[room]
    a = math.radians(angle_deg)
    return cx + radius * math.cos(a), cy + radius * math.sin(a)
