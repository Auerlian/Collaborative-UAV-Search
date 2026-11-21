"""Build the coverage grid from the same non-person geometry that RViz uses."""
from collections import Counter
from copy import copy
import csv
from itertools import product
import hashlib
import json
from pathlib import Path
import re
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation
import yaml
from target_mapping.map_3d import ROOT, build
from keybord_control.ma52_scene import AUDITED_CHECKSUMS_SHA256

HERE = Path(__file__).resolve().parent
MAP_CONFIG = ROOT / 'target_mapping/config/3d_map_config.yaml'
CALIBRATION = ROOT / 'mission_planner/resources/camera_calibration.json'
FRAME = 'gazebo_world_debug'


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def mesh_vertices(path):
    if path.suffix.lower() == '.obj':
        with path.open() as f:
            return np.array([list(map(float, line.split()[1:4])) for line in f if line.startswith('v ')])
    # The only other collision mesh in MA52 is one Z-up, cm COLLADA instance.
    doc = ET.parse(path)
    nodes = doc.findall('.//{*}visual_scene/{*}node')
    if (len(nodes) != 1 or doc.findtext('.//{*}up_axis') != 'Z_UP'
            or [c.tag.split('}')[-1] for c in nodes[0] if not c.tag.endswith('}extra')] != ['matrix', 'instance_geometry']):
        raise ValueError(f'unsupported mesh hierarchy: {path}')
    geo_id = nodes[0].find('{*}instance_geometry').get('url')[1:]
    mesh = doc.find(f".//{{*}}geometry[@id='{geo_id}']/{{*}}mesh")
    pos_id = mesh.find("{*}vertices/{*}input[@semantic='POSITION']").get('source')[1:]
    source = mesh.find(f"{{*}}source[@id='{pos_id}']")
    if int(source.find('{*}technique_common/{*}accessor').get('stride')) != 3:
        raise ValueError('unsupported COLLADA vertex stride')
    vertices = np.fromstring(source.findtext('{*}float_array'), sep=' ').reshape(-1, 3)
    transform = np.fromstring(nodes[0].findtext('{*}matrix'), sep=' ').reshape(4, 4)
    return (vertices @ transform[:3, :3].T + transform[:3, 3]) * float(doc.find('.//{*}asset/{*}unit').get('meter'))


def bounds(record, package, meshes):
    center = np.array(record['world_xyz_m'])
    scale = np.array(record['scale'])
    rotation = Rotation.from_quat(record['world_quaternion_xyzw'])
    if record['source_geometry'] == 'mesh':
        path = package / record['mesh_source_uri'].removeprefix('package://')
        if path not in meshes:
            meshes[path] = mesh_vertices(path)
        verts = rotation.apply(meshes[path] * scale) + center
        return np.array([verts.min(axis=0), verts.max(axis=0)])
    ext = abs(rotation.as_matrix()) @ (scale / 2)
    return np.array([center - ext, center + ext])


def blocked_segments(start, ends, boxes, margin=(0., 0., 0.)):
    """Closed segment versus closed AABBs, including parallel and grazing rays."""
    ends = np.asarray(ends, float).reshape(-1, 3)
    delta = ends[:, None, :] - start
    parallel = abs(delta) < 1e-12
    divisor = np.where(parallel, 1., delta)
    lo, hi = boxes[:, 0] - margin, boxes[:, 1] + margin
    a, b = (lo - start) / divisor, (hi - start) / divisor
    entry = np.where(parallel, -np.inf, np.minimum(a, b)).max(2)
    leave = np.where(parallel, np.inf, np.maximum(a, b)).min(2)
    outside = (parallel & ((start < lo) | (start > hi))).any(2)
    return ((np.maximum(entry, 0.) <= np.minimum(leave, 1.)) & ~outside).any(1)


class RegionMap:
    def __init__(self, config=None, world_path=None):
        self.cfg = yaml.safe_load((HERE/'config.yaml').read_text()) if config is None else config
        if self.cfg['map_source'] != 'sdf_debug':
            raise ValueError('SLAM_MAP_UNAVAILABLE: verified 3D geometry and frame registration required')
        
        # Auto-detect world_path from environment or use provided one
        if world_path is None:
            import os
            env_world = os.environ.get('GENERATED_WORLD_PATH')
            if env_world:
                world_path = Path(env_world)
        
        # If world_path is provided, use the generated world adapter
        if world_path is not None:
            from .generated_world_adapter import GeneratedWorldRegionMap
            adapter = GeneratedWorldRegionMap(Path(world_path), self.cfg)
            # Copy all attributes from adapter
            for attr in dir(adapter):
                if not attr.startswith('_'):
                    setattr(self, attr, getattr(adapter, attr))
            return
        
        map_cfg = yaml.safe_load(MAP_CONFIG.read_text())
        self.world = ROOT / map_cfg['world_file']
        self.sha = digest(self.world)
        package = self.world.parents[1]
        records, _ = build(map_cfg, package/'assets')
        checks_path = package/'checksums.json'
        if digest(checks_path) != AUDITED_CHECKSUMS_SHA256:
            raise ValueError('unverified MA52 package manifest')
        checks = json.loads(checks_path.read_text())
        used = {package/r['mesh_source_uri'][10:] for r in records if r['mesh_source_uri']}
        used.update((package/'assets').glob('fuel_*/model.sdf'))
        used.add(package/'coordinates/room_summary.csv')
        if any(checks.get(str(f.relative_to(package)))!=digest(f) for f in used):
            raise ValueError('SDF debug geometry or region metadata differs from the validated package')
        self.geometry_counts = dict(Counter(r['category'] for r in records))
        self.furniture_count = len({r['name'] for r in records if r['category']=='furniture'})
        self.cal = json.loads(CALIBRATION.read_text())
        self.k = np.array(self.cal['K']).reshape(3, 3)
        self.step = float(self.cfg['resolution_m'])
        self.layers = np.array(self.cfg['layers_m'], float)
        if not np.isfinite(self.step) or self.step <= 0 or self.layers.ndim!=2 or self.layers.shape[1]!=2:
            raise ValueError('invalid grid resolution or layer bounds')
        if (not np.isfinite(self.layers).all() or np.any(self.layers[:,1]<=self.layers[:,0])
                or not np.allclose(self.layers[:-1,1],self.layers[1:,0])):
            raise ValueError('height layers must have positive contiguous intervals')
        self.region = int(self.cfg['region'])
        self.regions, walls, obstacles, names = {}, [], [], []
        meshes = {}
        # Use only the two region columns. Person IDs, poses and counts are not inputs.
        with (package/'coordinates/room_summary.csv').open(encoding='utf-8-sig') as f:
            kinds = {r['room']:r['type'] for r in csv.DictReader(f)}
        for record in records:
            name = record['name']
            box = bounds(record, package, meshes)
            floor = re.fullmatch(r'room_(\d+)_floor', name)
            if floor:
                rid = int(floor[1])
                self.regions[rid] = dict(bounds=box[:, :2].tolist(), type=kinds.get(f'room_{rid}', 'unknown'),
                                         connected=[], doorways=[])
            if record['category'] != 'floor':
                obstacles.append(box)
                names.append(name)
                if record['category']=='wall' and box[0, 2] > 1.5:
                    walls.append(box)
        
        for box in walls:
            middle = box.mean(0)
            cross = np.argmin(box[1,:2] - box[0,:2])
            offset = np.eye(2)[cross] * (.02 + (box[1,cross]-box[0,cross])/2)
            sides = [self.region_at(middle[:2]+s*offset) for s in (-1, 1)]
            if None in sides or sides[0] == sides[1]:
                continue
            for rid, other in (sides, sides[::-1]):
                self.regions[rid]['connected'].append(other)
                self.regions[rid]['doorways'].append(dict(to=other, xy=middle[:2].tolist(),
                    width=float(np.max(box[1,:2]-box[0,:2])), headroom=float(box[0,2])))
        self.boxes = np.array(obstacles)
        edges = np.array([r['bounds'] for r in self.regions.values()])
        self.origin = edges[:,0].min(0)
        self.limit = edges[:,1].max(0)
        self.shape = tuple(np.ceil((self.limit-self.origin)/self.step).astype(int))
        world = ET.parse(self.world).find('world')
        self.ceiling_z = float(world.findtext("model[@name='ceiling']/link/visual/pose").split()[2])
        self.spawn = np.fromstring(world.find("frame[@name='drone_spawn_0']").findtext('pose'), sep=' ')[:3]
        for info in self.regions.values():
            edge = np.array(info['bounds'])
            hit = ((self.boxes[:,1,:2] >= edge[0]) & (self.boxes[:,0,:2] <= edge[1])).all(1)
            info['occupied_geometry'] = sorted(set(np.asarray(names)[hit]))
            info['connected'] = sorted(set(info['connected']))
        self.indices = np.array(list(product(range(self.shape[0]), range(self.shape[1]), range(len(self.layers)))))
        xy = self.origin+(self.indices[:,:2]+.5)*self.step
        layer = self.layers[self.indices[:,2]]
        self.xyz = np.column_stack((xy, layer.mean(1)))
        self.ids = np.array([rid if (rid:=self.region_at(p)) is not None else -1 for p in xy],dtype=int)
        # Positive volume overlap flags a cell conservatively even for a thin wall.
        half = np.column_stack((np.full_like(xy,self.step/2), (layer[:,1]-layer[:,0])/2))
        self.occupied = np.zeros(len(xy), bool)
        for lo, hi in self.boxes:
            self.occupied |= ((self.xyz+half > lo+1e-8) & (self.xyz-half < hi-1e-8)).all(1)
        self._select_room(self.region)

    def _select_room(self, region):
        if region not in self.regions:
            raise ValueError('unknown MA52 room')
        self.region = int(region)
        self.pilot = self.ids == self.region
        self.free = self.pilot & ~self.occupied
        edge = np.array(self.regions[self.region]['bounds'])
        nearby = ((self.boxes[:,1,:2]>=edge[0]) & (self.boxes[:,0,:2]<=edge[1])).all(1)
        self.local_boxes = self.boxes[nearby]

    def for_region(self, region):
        """Share the immutable world geometry, selecting masks for one room only."""
        room = copy(self)
        room.cfg = {**self.cfg, 'region': region}
        room._select_room(region)
        return room

    def region_at(self, xy):
        xy = np.asarray(xy)[:2]
        for rid, info in self.regions.items():
            lo, hi = info['bounds']
            if np.all(xy >= lo) and np.all(xy < hi):
                return rid
        return None

    def index_at(self, xyz):
        x, y, z = xyz
        ij = np.floor((np.array([x,y])-self.origin)/self.step).astype(int)
        k = np.flatnonzero((self.layers[:,0] <= z) & (z < self.layers[:,1]))
        if not len(k) or any(ij<0) or any(ij>=self.shape):
            return None
        return tuple(map(int, (*ij,k[0])))
