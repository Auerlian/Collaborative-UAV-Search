"""Generate the three-room triangle world (SDF) for the SLAM project.

The generated file is committed at ``worlds/three_rooms.sdf``. Regenerate it
after changing this file or ``world_geometry.py``::

    # from the package source directory (src/drone_slam_sim)
    python3 -m drone_slam_sim.world_builder --output worlds/three_rooms.sdf
    # or, after building the workspace
    ros2 run drone_slam_sim generate_world --output <path>/three_rooms.sdf

Design notes
------------
* Every room has a different set of objects with a different, asymmetric
  arrangement. The hexagonal rooms are identical, so the furniture is what
  makes place recognition (loop closure) possible later on.
* The straight line from a room centre to each of its doorways is kept free,
  and so is a disc of about 1.5 m around the centre, so the drone can fly
  centre -> door -> corridor -> door -> centre and spin in place.
* Corridors are long and look alike, which is a classic hard case for LiDAR
  odometry. Each corridor gets a different pattern of wall pilasters to
  break the symmetry a little.
* Everything is built from boxes, cylinders and spheres, so no external
  meshes or Fuel downloads are needed.
"""

import argparse
import math
from dataclasses import dataclass

from drone_slam_sim import world_geometry as geo

WORLD_NAME = 'three_rooms'

# --- Colours (r, g, b) -------------------------------------------------------
WALL = (0.85, 0.85, 0.80)
WOOD = (0.55, 0.38, 0.22)
DARK_WOOD = (0.35, 0.24, 0.14)
CARDBOARD = (0.76, 0.60, 0.42)
METAL = (0.55, 0.57, 0.60)
DARK_METAL = (0.25, 0.27, 0.30)
RED = (0.70, 0.15, 0.12)
BLUE = (0.18, 0.32, 0.65)
GREEN = (0.20, 0.50, 0.25)
YELLOW = (0.85, 0.70, 0.15)
WHITE = (0.95, 0.95, 0.95)
BLACK = (0.08, 0.08, 0.08)
ROOM_FLOOR = {
    'room1': (0.55, 0.42, 0.30),
    'room2': (0.32, 0.40, 0.58),
    'room3': (0.30, 0.52, 0.32),
}


# --- Primitive shapes --------------------------------------------------------
@dataclass
class Shape:
    kind: str        # 'box' | 'cylinder' | 'sphere'
    dims: tuple      # box: (sx, sy, sz) | cylinder: (radius, length) | sphere: (radius,)
    pose: tuple      # (x, y, z, roll, pitch, yaw) in the model frame
    color: tuple
    collide: bool = True


def box(size, xyz=(0.0, 0.0, None), rpy=(0.0, 0.0, 0.0), color=METAL, collide=True):
    """Box; if z is None it sits on the floor (z = height / 2)."""
    x, y, z = xyz
    if z is None:
        z = size[2] / 2.0
    return Shape('box', tuple(size), (x, y, z, *rpy), color, collide)


def cylinder(radius, length, xyz=(0.0, 0.0, None), rpy=(0.0, 0.0, 0.0), color=METAL,
             collide=True):
    """Upright cylinder; if z is None it stands on the floor."""
    x, y, z = xyz
    if z is None:
        z = length / 2.0
    return Shape('cylinder', (radius, length), (x, y, z, *rpy), color, collide)


def sphere(radius, xyz, color=METAL):
    return Shape('sphere', (radius,), (*xyz, 0.0, 0.0, 0.0), color)


# --- SDF serialisation -------------------------------------------------------
def _f(v: float) -> str:
    """Compact number formatting for SDF (4 decimals, no trailing zeros)."""
    s = f'{v:.4f}'.rstrip('0').rstrip('.')
    return '0' if s in ('-0', '') else s


def _geometry_xml(s: Shape) -> str:
    if s.kind == 'box':
        return f'<box><size>{" ".join(_f(d) for d in s.dims)}</size></box>'
    if s.kind == 'cylinder':
        return (f'<cylinder><radius>{_f(s.dims[0])}</radius>'
                f'<length>{_f(s.dims[1])}</length></cylinder>')
    if s.kind == 'sphere':
        return f'<sphere><radius>{_f(s.dims[0])}</radius></sphere>'
    raise ValueError(f'unknown shape kind {s.kind}')


def _material_xml(color) -> str:
    c = ' '.join(_f(v) for v in color)
    return (f'<material><ambient>{c} 1</ambient><diffuse>{c} 1</diffuse>'
            f'<specular>0.1 0.1 0.1 1</specular></material>')


def static_model(name: str, pose, shapes) -> str:
    """A static model with one link holding all shapes."""
    elems = []
    for i, s in enumerate(shapes):
        p = ' '.join(_f(v) for v in s.pose)
        g = _geometry_xml(s)
        if s.collide:
            elems.append(
                f'        <collision name="c{i}"><pose>{p}</pose>'
                f'<geometry>{g}</geometry></collision>')
        elems.append(
            f'        <visual name="v{i}"><pose>{p}</pose>'
            f'<geometry>{g}</geometry>{_material_xml(s.color)}</visual>')
    body = '\n'.join(elems)
    return (f'    <model name="{name}">\n'
            f'      <static>true</static>\n'
            f'      <pose>{" ".join(_f(v) for v in pose)}</pose>\n'
            f'      <link name="link">\n{body}\n      </link>\n'
            f'    </model>\n')


# --- Structure: rooms and corridors -----------------------------------------
def hex_room_walls(room: str) -> str:
    """Six walls around a room; walls that face a neighbour get a doorway."""
    a, t = geo.ROOM_APOTHEM, geo.WALL_THICKNESS
    h, w = geo.WALL_HEIGHT, geo.DOOR_WIDTH
    # Length of the outer face, so the boxes close the corners of the hexagon.
    full_len = 2.0 * (a + t) / math.sqrt(3.0)
    door_dirs = set()
    for other in geo.neighbours(room):
        deg = math.degrees(geo.direction(room, other))
        k = round(deg / 60.0) % 6
        if abs(deg - 60.0 * round(deg / 60.0)) > 1e-6:
            raise RuntimeError('door direction is not a multiple of 60 deg')
        door_dirs.add(k)

    shapes = []
    for k in range(6):
        theta = math.radians(60.0 * k)            # outward wall normal
        r_mid = a + t / 2.0
        cx, cy = r_mid * math.cos(theta), r_mid * math.sin(theta)
        tx, ty = -math.sin(theta), math.cos(theta)  # along the wall
        yaw = theta + math.pi / 2.0
        if k in door_dirs:
            seg = (full_len - w) / 2.0
            off = w / 2.0 + seg / 2.0
            for sgn in (1.0, -1.0):
                shapes.append(box((seg, t, h), (cx + sgn * off * tx, cy + sgn * off * ty, None),
                                  (0.0, 0.0, yaw), WALL))
        else:
            shapes.append(box((full_len, t, h), (cx, cy, None), (0.0, 0.0, yaw), WALL))

    # Coloured floor disc (visual only) so the rooms are easy to tell apart in the GUI.
    shapes.append(cylinder(a - 0.05, 0.004, (0.0, 0.0, 0.002), color=ROOM_FLOOR[room],
                           collide=False))
    cx, cy = geo.ROOM_CENTERS[room]
    return static_model(f'{room}_walls', (cx, cy, 0, 0, 0, 0), shapes)


# Pilasters per corridor: (fraction along the corridor from the first room, side +1/-1)
CORRIDOR_PILASTERS = {
    ('room1', 'room2'): [(0.25, 1), (0.60, -1)],
    ('room2', 'room3'): [(0.50, 1), (0.50, -1), (0.80, 1)],
    ('room3', 'room1'): [(0.20, -1), (0.40, -1), (0.75, 1)],
}


def corridor(src: str, dst: str) -> str:
    a, t = geo.ROOM_APOTHEM, geo.WALL_THICKNESS
    h, w = geo.WALL_HEIGHT, geo.DOOR_WIDTH
    phi = geo.direction(src, dst)
    (x0, y0), (x1, y1) = geo.ROOM_CENTERS[src], geo.ROOM_CENTERS[dst]
    length = geo.ROOM_DISTANCE - 2.0 * (a + t)   # between the outer faces of the rooms
    shapes = []
    for side in (1.0, -1.0):
        shapes.append(box((length + 0.02, t, h), (0.0, side * (w / 2.0 + t / 2.0), None),
                          color=WALL))
    for frac, side in CORRIDOR_PILASTERS[(src, dst)]:
        shapes.append(box((0.3, 0.15, h), ((frac - 0.5) * length, side * (w / 2.0 - 0.075), None),
                          color=WALL))
    return static_model(f'corridor_{src}_{dst}',
                        ((x0 + x1) / 2.0, (y0 + y1) / 2.0, 0, 0, 0, phi), shapes)


# --- Furniture ---------------------------------------------------------------
# Local frame of every object: origin on the floor, +x along the nearest wall,
# +y pointing towards the room centre (the placement code sets this up).

def shelf(items, width=2.0, depth=0.5, height=2.2):
    """Shelving unit. items: list of (x, level_index, (sx, sy, sz), color)."""
    levels = [0.10, 0.65, 1.20, 1.75, height - 0.02]
    s = [box((0.05, depth, height), (sx * (width / 2 - 0.025), 0.0, None), color=DARK_WOOD)
         for sx in (-1, 1)]
    s.append(box((width, 0.02, height), (0.0, -depth / 2 + 0.01, None), color=DARK_WOOD))
    s += [box((width, depth, 0.04), (0.0, 0.0, z), color=WOOD) for z in levels]
    for x, lvl, size, color in items:
        z = levels[lvl] + 0.02 + size[2] / 2.0
        s.append(box(size, (x, 0.02, z), color=color))
    return s


def crate_stack():
    return [box((0.8, 0.8, 0.8), (-0.45, 0.0, None), (0, 0, 0.10), CARDBOARD),
            box((0.8, 0.8, 0.8), (0.45, 0.05, None), color=CARDBOARD),
            box((0.6, 0.6, 0.6), (0.10, 0.0, 1.10), (0, 0, 0.35), CARDBOARD)]


def barrels():
    return [cylinder(0.3, 0.9, (0.0, 0.0, None), color=RED),
            cylinder(0.3, 0.9, (0.65, 0.0, None), color=BLUE),
            cylinder(0.3, 0.9, (0.32, 0.55, None), color=RED),
            cylinder(0.3, 0.9, (0.32, 0.18, 1.35), color=BLUE)]  # one stacked on top


def pallet():
    return [box((1.2, 1.0, 0.15), color=WOOD),
            box((0.6, 0.5, 0.5), (0.20, 0.10, 0.40), color=CARDBOARD),
            box((0.4, 0.4, 0.3), (-0.35, -0.20, 0.30), color=CARDBOARD)]


def pole(height=3.0):
    return [cylinder(0.08, height, color=YELLOW)]


def table_with_chair(length=1.6, width=0.8, height=0.75):
    s = [box((length, width, 0.05), (0.0, 0.0, height - 0.025), color=WOOD)]
    leg_h = height - 0.05
    for sx in (-1, 1):
        for sy in (-1, 1):
            s.append(cylinder(0.03, leg_h, (sx * (length / 2 - 0.08), sy * (width / 2 - 0.08), None),
                              color=DARK_METAL))
    cy = width / 2 + 0.35
    s.append(box((0.45, 0.45, 0.45), (0.2, cy, None), color=BLACK))              # seat
    s.append(box((0.45, 0.05, 0.50), (0.2, cy + 0.2, 0.70), color=BLACK))        # backrest
    return s


def cabinet():
    return [box((1.2, 0.5, 1.8), color=METAL),
            box((0.04, 0.03, 0.30), (-0.05, 0.265, 1.0), color=BLACK),
            box((0.04, 0.03, 0.30), (0.05, 0.265, 1.0), color=BLACK)]


def whiteboard():
    """Wall-mounted board (floats in front of the wall)."""
    return [box((2.0, 0.04, 1.2), (0.0, 0.0, 1.6), color=WHITE),
            box((2.0, 0.10, 0.03), (0.0, 0.05, 0.99), color=METAL)]


def desk_with_monitor():
    return [box((1.8, 0.7, 0.75), color=DARK_WOOD),
            box((0.08, 0.08, 0.15), (0.0, -0.15, 0.825), color=BLACK),
            box((0.6, 0.05, 0.40), (0.0, -0.15, 1.10), color=BLACK)]


def pillar():
    return [cylinder(0.3, geo.WALL_HEIGHT, color=WHITE)]


def tank():
    return [cylinder(0.8, 2.2, color=GREEN),
            sphere(0.8, (0.0, 0.0, 2.2), color=GREEN),
            cylinder(0.85, 0.10, (0.0, 0.0, 1.2), color=DARK_METAL)]  # ring around the tank


def column(height):
    return [cylinder(0.2, height, color=METAL)]


def stairs(steps=4, width=1.2, depth=0.4, rise=0.25):
    # Highest step at the back (towards the wall), lowest towards the room centre.
    return [box((width, depth, rise * (i + 1)), (0.0, 0.6 - depth * i, None), color=METAL)
            for i in range(steps)]


def ramp():
    return [box((1.0, 1.8, 0.10), (0.0, 0.0, 0.30), (0.30, 0.0, 0.0), color=YELLOW),
            box((1.0, 0.3, 0.45), (0.0, -0.75, None), color=DARK_METAL)]  # support under the high end


def workbench():
    s = [box((1.8, 0.7, 0.05), (0.0, 0.0, 0.90), color=WOOD)]
    for sx in (-1, 1):
        for sy in (-1, 1):
            s.append(box((0.06, 0.06, 0.875), (sx * 0.84, sy * 0.29, None), color=DARK_METAL))
    s.append(box((0.20, 0.15, 0.15), (0.60, 0.10, 1.00), color=BLUE))    # vice
    s.append(box((0.50, 0.25, 0.25), (-0.40, -0.10, 1.05), color=RED))   # toolbox
    s.append(box((1.8, 0.03, 1.0), (0.0, -0.33, 1.60), color=CARDBOARD))  # pegboard
    return s


# (model name suffix, radius from room centre [m], angle [deg], shapes)
# Door directions: room1 -> 0 and 60 deg, room2 -> 120 and 180 deg,
#                  room3 -> 240 and 300 deg. Keep those directions clear.
ROOM_OBJECTS = {
    # Warehouse: shelves, crates, barrels, pallet
    'room1': [
        ('shelf_a', 4.1, 180, shelf([(-0.6, 1, (0.4, 0.35, 0.3), CARDBOARD),
                                     (0.5, 1, (0.6, 0.35, 0.4), CARDBOARD),
                                     (0.2, 2, (0.8, 0.40, 0.3), BLUE),
                                     (-0.5, 3, (0.5, 0.40, 0.4), CARDBOARD)])),
        ('shelf_b', 4.1, 240, shelf([(0.0, 0, (1.2, 0.40, 0.45), RED),
                                     (-0.7, 2, (0.3, 0.30, 0.3), CARDBOARD),
                                     (0.6, 3, (0.6, 0.40, 0.35), CARDBOARD)])),
        ('crates', 3.3, 300, crate_stack()),
        ('barrels', 3.6, 120, barrels()),
        ('pallet', 2.5, 210, pallet()),
        ('pole', 2.0, 270, pole()),
    ],
    # Office: tables with chairs, cabinet, whiteboard, desk, pillar
    'room2': [
        ('table_a', 2.6, 0, table_with_chair()),
        ('table_b', 2.6, 270, table_with_chair(length=1.2, width=1.2)),
        ('cabinet', 4.15, 60, cabinet()),
        ('whiteboard', 4.3, 300, whiteboard()),
        ('desk', 3.9, 240, desk_with_monitor()),
        ('pillar', 2.0, 40, pillar()),
    ],
    # Workshop: tank, columns of different heights, stairs, ramp, workbench
    'room3': [
        ('tank', 3.3, 90, tank()),
        ('column_low', 3.4, 0, column(1.0)),
        ('column_mid', 3.4, 20, column(1.8)),
        ('column_high', 3.4, 40, column(2.6)),
        ('stairs', 3.7, 180, stairs()),
        ('ramp', 2.6, 150, ramp()),
        ('workbench', 4.0, 120, workbench()),
    ],
}


def room_objects(room: str) -> str:
    out = []
    for suffix, radius, angle_deg, shapes in ROOM_OBJECTS[room]:
        x, y = geo.polar(room, radius, angle_deg)
        yaw = math.radians(angle_deg) + math.pi / 2.0  # local +y -> room centre
        out.append(static_model(f'{room}_{suffix}', (x, y, 0, 0, 0, yaw), shapes))
    return ''.join(out)


# --- World -------------------------------------------------------------------
def build_world() -> str:
    cx = sum(c[0] for c in geo.ROOM_CENTERS.values()) / 3.0
    cy = sum(c[1] for c in geo.ROOM_CENTERS.values()) / 3.0
    models = ''.join(hex_room_walls(r) for r in geo.ROOM_CENTERS)
    models += ''.join(corridor(a, b) for a, b in geo.CORRIDORS)
    models += ''.join(room_objects(r) for r in geo.ROOM_CENTERS)
    return f'''<?xml version="1.0"?>
<!--
  AUTO-GENERATED by drone_slam_sim/world_builder.py. Do not edit by hand.
  Change world_geometry.py / world_builder.py and regenerate instead.
-->
<sdf version="1.9">
  <world name="{WORLD_NAME}">
    <!-- 2 ms physics step (500 Hz). The IMU runs at the same rate, see drone_model.py -->
    <physics name="2ms" type="ignored">
      <max_step_size>0.002</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>

    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>

    <gravity>0 0 -9.81</gravity>
    <scene>
      <ambient>0.4 0.4 0.4 1</ambient>
      <background>0.7 0.7 0.7 1</background>
      <grid>false</grid>
    </scene>

    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>{_f(cx)} {_f(cy)} 20 0 0 0</pose>
      <diffuse>0.8 0.8 0.8 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.4 0.2 -0.9</direction>
    </light>

    <model name="ground_plane">
      <static>true</static>
      <pose>{_f(cx)} {_f(cy)} 0 0 0 0</pose>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>80 80</size></plane></geometry>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>80 80</size></plane></geometry>
          {_material_xml((0.6, 0.6, 0.6))}
        </visual>
      </link>
    </model>

{models}  </world>
</sdf>
'''


def main(args=None):
    parser = argparse.ArgumentParser(description='Generate the three-room SDF world.')
    parser.add_argument('--output', default='three_rooms.sdf', help='output .sdf path')
    ns = parser.parse_args(args)
    with open(ns.output, 'w', encoding='utf-8') as f:
        f.write(build_world())
    print(f'Wrote {ns.output}')


if __name__ == '__main__':
    main()
