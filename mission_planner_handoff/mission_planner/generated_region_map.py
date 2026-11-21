"""RegionMap adapter for Alex's procedural generated worlds.

This builds the planner's anonymous, static geometry grid from the same
generator inputs used to write the world SDF. Target poses are deliberately
not included in the map. It is an SDF-debug map adapter, not a SLAM adapter.
"""
from __future__ import annotations

from copy import copy
import hashlib
import json
from pathlib import Path
import re
import sys

import numpy as np
from scipy.spatial.transform import Rotation
import yaml

PROJECT_ROOT = Path(__file__).resolve().parents[2]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

import generate_world as gw
from .region_map import blocked_segments

HERE = Path(__file__).resolve().parent
FRAME = 'map'


class GeneratedRegionMap:
    """Build the planner's RegionMap contract from deterministic generator data.

    Args:
        seed: Seed passed to ``generate_world.generate``.
        settings: Generator ``Settings``. Defaults match ``generate_world.py``.
        config: Search-grid configuration. Defaults to Fan's tuned grid settings.
        region: Region to search. Defaults to the generated fleet's first spawn room.
        world_path: Optional generated SDF whose exact bytes identify this map.
    """

    def __init__(self, seed=0, settings=None, config=None, region=None, world_path=None,
                 drone_sdf=None):
        self.seed = int(seed)
        self.settings = settings or gw.Settings()
        self.cfg = yaml.safe_load((HERE / 'config.yaml').read_text()) if config is None else dict(config)
        self.cfg['map_source'] = 'generated_sdf'
        self.map_source = 'generated_sdf'
        self.frame_id = FRAME
        self.regions = {}
        rooms, types, walls, doors, furniture, _targets, spawns, _decor, _notes = gw.generate(
            self.seed, self.settings, False)
        self.spawns = spawns
        self.region = int(spawns[0].room if region is None else region)
        if world_path is not None:
            self.world = Path(world_path).resolve()
            self.sha = hashlib.sha256(self.world.read_bytes()).hexdigest()
        else:
            self.world = None
            identity = json.dumps(
                {'generator_version': gw.GENERATOR_VERSION, 'seed': self.seed,
                 'settings': self.settings.__dict__}, sort_keys=True, separators=(',', ':'))
            self.sha = hashlib.sha256(identity.encode()).hexdigest()

        doorways = {i: [] for i in range(len(rooms))}
        connections = {i: [] for i in range(len(rooms))}
        for door in doors:
            xy = ([door.coord, door.centre] if door.axis == 'x'
                  else [door.centre, door.coord])
            for rid, other in ((door.a, door.b), (door.b, door.a)):
                connections[rid].append(other)
                doorways[rid].append({'to': other, 'xy': xy, 'width': gw.DOOR_WIDTH,
                                      'headroom': gw.DOOR_HEIGHT})
        for rid, (room, kind) in enumerate(zip(rooms, types)):
            self.regions[rid] = {
                'bounds': [[room.x, room.y], [room.x + room.w, room.y + room.h]],
                'type': kind,
                'connected': sorted(set(connections[rid])),
                'doorways': sorted(doorways[rid], key=lambda d: (d['to'], d['xy'])),
            }
        if self.region not in self.regions:
            raise ValueError(f'unknown generated room {self.region}')

        boxes, names = [], []
        for wall in walls:
            for centre, size in gw.wall_boxes(wall, doors):
                centre, size = np.asarray(centre, float), np.asarray(size, float)
                boxes.append(np.stack((centre - size / 2, centre + size / 2)))
                names.append(wall.name)
        for rid, items in enumerate(furniture):
            for item in items:
                # ``rect`` is the generator's world-axis-aligned furniture
                # footprint, including the model's centre and yaw transform.
                x0, y0, x1, y1 = item.rect
                boxes.append(np.array([[x0, y0, item.z], [x1, y1, item.top]], float))
                names.append(f'room_{rid}_{item.model.name}')
        self.boxes = np.asarray(boxes, float).reshape(-1, 2, 3)
        self.ceiling_z = float(gw.WALL_HEIGHT)
        self.spawn = np.array([spawns[0].x, spawns[0].y, gw.SPAWN_HEIGHT], float)
        self.step = float(self.cfg['resolution_m'])
        self.layers = np.asarray(self.cfg['layers_m'], float)
        if not np.isfinite(self.step) or self.step <= 0:
            raise ValueError('grid resolution must be positive and finite')
        if (self.layers.ndim != 2 or self.layers.shape[1] != 2 or
                not np.isfinite(self.layers).all() or np.any(self.layers[:, 1] <= self.layers[:, 0]) or
                not np.allclose(self.layers[:-1, 1], self.layers[1:, 0])):
            raise ValueError('height layers must be positive, contiguous intervals')

        if drone_sdf is None:
            candidate = PROJECT_ROOT / 'mission_planner_handoff/current_others/runtime_project/drone.sdf'
            drone_sdf = candidate if candidate.is_file() else PROJECT_ROOT / 'drone.sdf'
        drone_sdf = Path(drone_sdf)
        self.drone_sdf = drone_sdf.resolve()
        self.drone_model_sha256 = hashlib.sha256(self.drone_sdf.read_bytes()).hexdigest()
        sensor = gw.ET.parse(drone_sdf).find(".//sensor[@name='rgbcam']")
        if sensor is None or sensor.find('camera') is None:
            raise ValueError('root drone SDF has no rgbcam camera')
        camera = sensor.find('camera')
        width, height = (int(camera.findtext(f'image/{axis}')) for axis in ('width', 'height'))
        hfov = float(camera.findtext('horizontal_fov'))
        focal = width / (2 * np.tan(hfov / 2))
        mount = [float(v) for v in sensor.findtext('pose', '0 0 0 0 0 0').split()]
        if len(mount) != 6:
            raise ValueError('camera mount must have six SDF pose values')
        self.k = np.array([[focal, 0, width / 2], [0, focal, height / 2], [0, 0, 1]], float)
        self.cal = {
            'K': self.k.reshape(-1).tolist(),
            'resolution': {'width': width, 'height': height},
            'clip_m': {'near': float(camera.findtext('clip/near')),
                       'far': float(camera.findtext('clip/far'))},
            'horizontal_fov': {'rad': hfov},
            'camera_pose_xyz_rpy': mount,
        }
        self.camera_offset = np.asarray(mount[:3], float)
        self.camera_rpy = np.asarray(mount[3:], float)
        self.camera_frame = sensor.findtext('gz_frame_id', 'drone_0::base_link::rgbcam')
        self.optical_frame = camera.findtext('optical_frame_id', self.camera_frame)

        edges = np.array([r['bounds'] for r in self.regions.values()])
        self.origin = edges[:, 0].min(0)
        self.limit = edges[:, 1].max(0)
        self.shape = tuple(np.ceil((self.limit - self.origin) / self.step).astype(int))
        self.indices = np.array([(i, j, k) for i in range(self.shape[0])
                                 for j in range(self.shape[1]) for k in range(len(self.layers))], int)
        xy = self.origin + (self.indices[:, :2] + .5) * self.step
        layer = self.layers[self.indices[:, 2]]
        self.xyz = np.column_stack((xy, layer.mean(1)))
        self.ids = np.array([self.region_at(p) if self.region_at(p) is not None else -1 for p in xy], int)
        self.occupied = np.zeros(len(self.xyz), bool)
        half = np.column_stack((np.full((len(xy), 2), self.step / 2),
                                (layer[:, 1] - layer[:, 0]) / 2))
        for lo, hi in self.boxes:
            self.occupied |= ((self.xyz + half > lo + 1e-8) &
                              (self.xyz - half < hi - 1e-8)).all(1)
        self.geometry_names = names
        self._select_room(self.region)

    @classmethod
    def from_world(cls, world_path, config=None, drone_sdf=None):
        """Rebuild the map only when the SDF declares supported generator inputs."""
        world_path = Path(world_path).resolve()
        header = world_path.read_text(encoding='utf-8').splitlines()[1:2]
        match = re.fullmatch(r'<!-- generate_world\.py v([^:]+): seed=(\d+) (.+) -->', header[0].strip()) if header else None
        if not match or match.group(1) != gw.GENERATOR_VERSION:
            raise ValueError('generated SDF has no supported generator provenance header')
        raw = dict(token.split('=', 1) for token in match.group(3).split())
        defaults = gw.Settings()
        settings = {}
        for key, default in defaults.__dict__.items():
            if key not in raw:
                raise ValueError(f'generated SDF provenance is missing {key}')
            settings[key] = (type(default)(raw[key]) if not isinstance(default, bool) else raw[key].lower() == 'true')
        world = gw.ET.parse(world_path).getroot().find('world')
        if world is None or world.get('name') != 'generated_world':
            raise ValueError('generated SDF world identity is invalid')
        return cls(int(match.group(2)), gw.Settings(**settings), config=config,
                   world_path=world_path, drone_sdf=drone_sdf)

    def _select_room(self, region):
        if region not in self.regions:
            raise ValueError(f'unknown generated room {region}')
        self.region = int(region)
        self.pilot = self.ids == self.region
        self.free = self.pilot & ~self.occupied
        edge = np.asarray(self.regions[self.region]['bounds'])
        near = ((self.boxes[:, 1, :2] >= edge[0]) & (self.boxes[:, 0, :2] <= edge[1])).all(1)
        self.local_boxes = self.boxes[near]

    def for_region(self, region):
        """Return a room-scoped view sharing the immutable world geometry."""
        room = copy(self)
        room.cfg = {**self.cfg, 'region': int(region)}
        room._select_room(region)
        return room

    def region_at(self, xy):
        xy = np.asarray(xy, float)[:2]
        for rid, info in self.regions.items():
            lo, hi = info['bounds']
            if np.all(xy >= lo) and np.all(xy < hi):
                return rid
        return None

    def index_at(self, xyz):
        x, y, z = xyz
        ij = np.floor((np.array([x, y]) - self.origin) / self.step).astype(int)
        layer = np.flatnonzero((self.layers[:, 0] <= z) & (z < self.layers[:, 1]))
        if not len(layer) or np.any(ij < 0) or np.any(ij >= self.shape):
            return None
        return tuple(map(int, (*ij, layer[0])))

    def camera_pose(self, position, quaternion):
        from target_mapping.geometry import camera_pose
        return camera_pose(position, quaternion, self.camera_offset, self.camera_rpy)
