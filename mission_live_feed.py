"""Live feed for Mission Control's final demo, and its recording.

Runs beside room_mission_node.py in the Combined Mission launch (same ROS domain, simulation time) and writes,
into ``--out`` (mission_runs/missions/<run>/live/):

    world.json        static layers: rooms, walls and furniture, Fan's search grid, the true targets
    state.json        every 0.25 s: drones (Gazebo truth, navigation pose, speed, room, role, task, battery),
                      the mission's tasks and coverage, mission control (hazards, incidents), targets found
    octomap.json      the occupied cells the navigators avoid (the LiDAR OctoMap), when it changes
    cam_<n>.jpg       each drone's latest camera frame
    frames.jsonl      the recording: one state line every 0.5 s of simulation time
    octomap/<ms>.json and cams/<n>/<ms>.jpg   recorded map snapshots (every 5 s) and frames (1 Hz)

Targets are found by the team's chameleon YOLO detector (mission_target_detector.py publishes its boxes on
/mission_live/detections). This node places each box on the floor from the drone's navigation pose and the
camera mount, merges sightings within 1 m into one target, and confirms a target seen twice. The true target
positions are kept only to say whether a confirmed target matches one (a check for the demo, not an input).

    python3 mission_live_feed.py --world world.sdf --drones 3 --out <dir> --mission <mission.json>
"""
from __future__ import annotations

import argparse
from collections import deque
import json
import math
import os
from pathlib import Path
import threading
import time
import xml.etree.ElementTree as ET

import numpy as np

from target_map import camera_from_sdf, OCTOMAP_STEP_M, TARGET_MATCH_M, TargetMap  # noqa: F401  (TargetMap is also imported from here by tests)

STATE_PERIOD_S = 0.25          # wall seconds between state.json writes
RECORD_PERIOD_S = 0.5          # simulation seconds between recorded state lines
CAMERA_RECORD_PERIOD_S = 1.0   # simulation seconds between recorded camera frames per drone
OCTOMAP_RECORD_PERIOD_S = 5.0  # simulation seconds between recorded OctoMap snapshots
CAMERA_WIDTH = 480             # recorded and served frames are scaled to this width
SPEED_WINDOW_S = 1.0


def write_atomic(path: Path, data: bytes) -> None:
    tmp = path.with_name(path.name + '.tmp')
    tmp.write_bytes(data)
    os.replace(tmp, path)


def yaw_of(q) -> float:
    x, y, z, w = q
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def true_targets(world: Path) -> list:
    """The generator's targets (models target_<n>) and their positions, from the SDF."""
    out = []
    root = ET.parse(world).getroot()
    for model in root.iter('model'):
        name = model.get('name', '')
        if not name.startswith('target_'):
            continue
        pose = [float(v) for v in (model.findtext('pose') or '0 0 0 0 0 0').split()]
        out.append({'name': name, 'xy': [round(pose[0], 2), round(pose[1], 2)]})
    return out


def mission_targets(found: dict | None, truth: list) -> dict | None:
    """The mission's own confirmed targets (exploration mode), each marked with the true target it matches, for the
    display only: the mission never sees the true positions."""
    if not found:
        return None
    out = dict(found)
    out['found'] = []
    for t in found.get('found', []):
        match = min(truth, key=lambda r: math.dist(r['xy'], t['xy']), default=None)
        out['found'].append({**t, 'matches': match['name'] if match and math.dist(match['xy'], t['xy']) <= TARGET_MATCH_M
                             else None})
    out['matched_count'] = len({t['matches'] for t in out['found'] if t['matches']})
    return out


def world_layers(world: Path, drones: int) -> dict:
    """Static layers for the five views, from the same map the mission plans on (Fan's GeneratedRegionMap)."""
    import room_mission as rm
    grid = rm.load_world(world)
    rooms = rm.Rooms(grid)
    regions = []
    for rid in sorted(grid.regions):
        info = grid.regions[rid]
        regions.append({'id': int(rid), 'label': rooms.label(rid), 'type': str(info['type']),
                        'bounds': [[round(float(v), 3) for v in corner] for corner in info['bounds']],
                        'doors': [{'to': int(d['to']), 'xy': [round(float(v), 3) for v in d['xy']]}
                                  for d in info.get('doorways', [])]})
    boxes = [[round(float(v), 3) for v in (*lo, *hi)] for lo, hi in grid.boxes]
    # Fan's search grid at the search height: one cell per (i, j) in the layer around the search altitude.
    layer = int(np.argmin([abs((lo + hi) / 2 - rm.SEARCH_ALTITUDE_M) for lo, hi in grid.layers]))
    pick = grid.indices[:, 2] == layer
    nx, ny = int(grid.shape[0]), int(grid.shape[1])
    room_of = np.full((nx, ny), -1, int)
    occupied = np.zeros((nx, ny), bool)
    ij = grid.indices[pick][:, :2]
    room_of[ij[:, 0], ij[:, 1]] = grid.ids[pick]
    occupied[ij[:, 0], ij[:, 1]] = grid.occupied[pick]
    return {
        'schema': 'mission-live-world-v1',
        'world': str(world), 'drones': [f'drone{n + 1}' for n in range(drones)],
        'regions': regions, 'boxes': boxes, 'ceiling_z': float(grid.ceiling_z),
        'search_altitude_m': rm.SEARCH_ALTITUDE_M,
        'grid': {'origin': [round(float(v), 3) for v in grid.origin], 'step': float(grid.step), 'shape': [nx, ny],
                 'layer_m': [float(v) for v in grid.layers[layer]],
                 # row-major over i (x) then j (y); -1 outside every room
                 'room': room_of.reshape(-1).tolist(), 'occupied': occupied.reshape(-1).astype(int).tolist()},
        # The camera of the drone that flies (px4_demo/drone.sdf, 1.2 rad), not the planning model's (Fan's map
        # uses runtime_project/drone.sdf): with the planning model's focal length targets were placed ~20% off.
        'camera': camera_from_sdf(Path(__file__).resolve().parent / 'px4_demo' / 'drone.sdf'),
        'targets': true_targets(world),
        'spawn': [round(float(v), 3) for v in grid.spawn],
    }


