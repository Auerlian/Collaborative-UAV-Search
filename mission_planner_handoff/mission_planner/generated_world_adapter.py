"""Adapter to build RegionMap from Alex's generated worlds instead of MA52 SDF.

This adapter reads the world.sdf file created by generate_world.py and extracts the room
structure directly from the SDF comments and geometry, building a RegionMap compatible with
Fan's room search planner.
"""
from collections import Counter
from copy import copy
import json
from pathlib import Path
import re
import xml.etree.ElementTree as ET

import numpy as np
import yaml


WALL_HEIGHT = 2.5
WALL_THICKNESS = 0.1
DOOR_WIDTH = 1.0
DOOR_HEIGHT = 2.1


def parse_generated_world_sdf(world_path: Path) -> dict:
    """Extract world generation metadata and structure from generated SDF."""
    world = ET.parse(world_path).getroot().find('world')
    if world is None:
        raise ValueError(f'No world element in {world_path}')
    
    # Parse metadata from comment
    with world_path.open('r', encoding='utf-8') as f:
        content = f.read()
    
    seed_match = re.search(r'seed=(\d+)', content)
    seed = int(seed_match.group(1)) if seed_match else 0
    
    # Identify room floors to determine room structure
    rooms_data = {}
    room_floors = [m for m in world.findall('model') if m.get('name', '').endswith('_floor')]
    
    for floor_model in room_floors:
        name = floor_model.get('name')
        match = re.match(r'room_(\d+)_floor', name)
        if not match:
            continue
        room_id = int(match.group(1))
        
        # Extract pose and size from floor geometry
        link = floor_model.find('link')
        if link is None:
            continue
        
        visual = link.find('visual')
        if visual is None:
            continue
            
        pose_elem = visual.find('geometry/box/size')
        if pose_elem is not None:
            size = [float(x) for x in pose_elem.text.split()]
            # Box size is (width, depth, thickness)
            w, h, _ = size
        else:
            continue
        
        pose_elem = link.find('pose')
        if pose_elem is not None:
            pose = [float(x) for x in pose_elem.text.split()]
            cx, cy, cz = pose[:3]
        else:
            cx, cy, cz = 0, 0, 0
        
        # Room bounds: centered on pose
        rooms_data[room_id] = {
            'bounds': [[cx - w/2, cy - h/2], [cx + w/2, cy + h/2]],
            'type': 'unknown',
            'connected': [],
            'doorways': [],
            'occupied_geometry': []
        }
    
    # Try to determine room types from furniture
    for model in world.findall('model'):
        name = model.get('name', '')
        # Furniture naming: room_N_furnituretype_K
        match = re.match(r'room_(\d+)_(\w+)_\d+', name)
        if match:
            room_id = int(match.group(1))
            furniture_type = match.group(2)
            
            if room_id in rooms_data:
                rooms_data[room_id]['occupied_geometry'].append(name)
                
                # Infer room type from furniture
                if rooms_data[room_id]['type'] == 'unknown':
                    if 'bed' in furniture_type:
                        rooms_data[room_id]['type'] = 'bedroom'
                    elif 'bathtub' in furniture_type or 'toilet' in furniture_type:
                        rooms_data[room_id]['type'] = 'bathroom'
                    elif 'sofa' in furniture_type or 'tv' in furniture_type:
                        rooms_data[room_id]['type'] = 'living_room'
                    elif any(x in furniture_type for x in ['dining', 'table']):
                        rooms_data[room_id]['type'] = 'dining_room'
                    elif any(x in furniture_type for x in ['kitchen', 'counter', 'stove']):
                        rooms_data[room_id]['type'] = 'kitchen'
    
    # Find doors to determine connectivity
    for model in world.findall('model'):
        name = model.get('name', '')
        if 'door' in name.lower():
            # Door names may indicate connected rooms, but in generated worlds
            # we need to infer from geometry. For now, mark as needing discovery.
            pass
    
    # Determine connectivity by checking which rooms share walls
    room_ids = sorted(rooms_data.keys())
    for i, rid_a in enumerate(room_ids):
        bounds_a = rooms_data[rid_a]['bounds']
        for rid_b in room_ids[i+1:]:
            bounds_b = rooms_data[rid_b]['bounds']
            
            # Check if rooms share a wall (adjacent with small gap)
            # Horizontal adjacency
            if abs(bounds_a[1][0] - bounds_b[0][0]) < 0.3 or abs(bounds_a[0][0] - bounds_b[1][0]) < 0.3:
                # Check y overlap
                if not (bounds_a[1][1] < bounds_b[0][1] or bounds_a[0][1] > bounds_b[1][1]):
                    # Assume door exists between adjacent rooms
                    rooms_data[rid_a]['connected'].append(rid_b)
                    rooms_data[rid_b]['connected'].append(rid_a)
                    
                    # Calculate door position
                    y_min = max(bounds_a[0][1], bounds_b[0][1])
                    y_max = min(bounds_a[1][1], bounds_b[1][1])
                    door_y = (y_min + y_max) / 2
                    door_x = (bounds_a[1][0] + bounds_b[0][0]) / 2 if bounds_a[1][0] < bounds_b[0][0] else (bounds_a[0][0] + bounds_b[1][0]) / 2
                    
                    rooms_data[rid_a]['doorways'].append({
                        'to': rid_b,
                        'xy': [door_x, door_y],
                        'width': DOOR_WIDTH,
                        'headroom': DOOR_HEIGHT
                    })
                    rooms_data[rid_b]['doorways'].append({
                        'to': rid_a,
                        'xy': [door_x, door_y],
                        'width': DOOR_WIDTH,
                        'headroom': DOOR_HEIGHT
                    })
            
            # Vertical adjacency
            elif abs(bounds_a[1][1] - bounds_b[0][1]) < 0.3 or abs(bounds_a[0][1] - bounds_b[1][1]) < 0.3:
                # Check x overlap
                if not (bounds_a[1][0] < bounds_b[0][0] or bounds_a[0][0] > bounds_b[1][0]):
                    if rid_b not in rooms_data[rid_a]['connected']:
                        rooms_data[rid_a]['connected'].append(rid_b)
                        rooms_data[rid_b]['connected'].append(rid_a)
                        
                        x_min = max(bounds_a[0][0], bounds_b[0][0])
                        x_max = min(bounds_a[1][0], bounds_b[1][0])
                        door_x = (x_min + x_max) / 2
                        door_y = (bounds_a[1][1] + bounds_b[0][1]) / 2 if bounds_a[1][1] < bounds_b[0][1] else (bounds_a[0][1] + bounds_b[1][1]) / 2
                        
                        rooms_data[rid_a]['doorways'].append({
                            'to': rid_b,
                            'xy': [door_x, door_y],
                            'width': DOOR_WIDTH,
                            'headroom': DOOR_HEIGHT
                        })
                        rooms_data[rid_b]['doorways'].append({
                            'to': rid_a,
                            'xy': [door_x, door_y],
                            'width': DOOR_WIDTH,
                            'headroom': DOOR_HEIGHT
                        })
    
    # Find spawn point
    spawn_frames = world.findall('frame')
    spawn = None
    for frame in spawn_frames:
        if frame.get('name') == 'drone_spawn_0':
            pose_text = frame.findtext('pose')
            if pose_text:
                pose = [float(x) for x in pose_text.split()]
                spawn = np.array(pose[:3])
                break
    
    if spawn is None:
        # Default spawn if not found
        spawn = np.array([0.0, 0.0, 0.06])
    
    return {
        'seed': seed,
        'rooms': rooms_data,
        'spawn': spawn,
        'ceiling_z': WALL_HEIGHT,
        'world_name': world.get('name', 'generated_world')
    }


class GeneratedWorldRegionMap:
    """RegionMap built from a generated world instead of MA52."""
    
    def __init__(self, world_path: Path, config=None):
        """Build region map from generated world SDF."""
        config_path = Path(__file__).parent / 'config.yaml'
        self.cfg = yaml.safe_load(config_path.read_text()) if config is None else config
        
        if self.cfg['map_source'] != 'sdf_debug':
            raise ValueError('SLAM_MAP_UNAVAILABLE: verified 3D geometry and frame registration required')
        
        # Load camera calibration
        cal_path = Path(__file__).parent / 'resources' / 'camera_calibration.json'
        self.cal = json.loads(cal_path.read_text())
        self.k = np.array(self.cal['K']).reshape(3, 3)
        
        # Parse the generated world
        world_data = parse_generated_world_sdf(world_path)
        
        self.world = world_path
        self.sha = 'generated'  # No checksum validation for generated worlds
        self.frame_id = 'gazebo_world_debug'  # TF frame for SDF debug mode
        self.regions = world_data['rooms']
        self.spawn = world_data['spawn']
        self.ceiling_z = world_data['ceiling_z']
        
        # Grid configuration
        self.step = float(self.cfg['resolution_m'])
        self.layers = np.array(self.cfg['layers_m'], float)
        
        if not np.isfinite(self.step) or self.step <= 0 or self.layers.ndim != 2 or self.layers.shape[1] != 2:
            raise ValueError('invalid grid resolution or layer bounds')
        if (not np.isfinite(self.layers).all() or np.any(self.layers[:, 1] <= self.layers[:, 0])
                or not np.allclose(self.layers[:-1, 1], self.layers[1:, 0])):
            raise ValueError('height layers must have positive contiguous intervals')
        
        self.region = int(self.cfg['region'])
        
        # Geometry counts for compatibility
        self.geometry_counts = {}
        self.furniture_count = sum(len(r['occupied_geometry']) for r in self.regions.values())
        
        # Build the obstacle boxes from SDF
        self.boxes = self._build_obstacle_boxes(world_path)
        
        # Calculate grid bounds
        edges = np.array([[r['bounds'][0], r['bounds'][1]] for r in self.regions.values()])
        self.origin = edges[:, 0].min(0)
        self.limit = edges[:, 1].max(0)
        self.shape = tuple(np.ceil((self.limit - self.origin) / self.step).astype(int))
        
        # Build coverage grid
        from itertools import product
        self.indices = np.array(list(product(range(self.shape[0]), range(self.shape[1]), range(len(self.layers)))))
        xy = self.origin + (self.indices[:, :2] + 0.5) * self.step
        layer = self.layers[self.indices[:, 2]]
        self.xyz = np.column_stack((xy, layer.mean(1)))
        
        self.ids = np.array([rid if (rid := self.region_at(p)) is not None else -1 for p in xy], dtype=int)
        
        # Mark occupied cells
        half = np.column_stack((np.full_like(xy, self.step / 2), (layer[:, 1] - layer[:, 0]) / 2))
        self.occupied = np.zeros(len(xy), bool)
        for lo, hi in self.boxes:
            self.occupied |= ((self.xyz + half > lo + 1e-8) & (self.xyz - half < hi - 1e-8)).all(1)
        
        # Select initial region
        self._select_room(self.region)
    
    def _build_obstacle_boxes(self, world_path: Path) -> np.ndarray:
        """Build axis-aligned bounding boxes for all obstacles from SDF."""
        world = ET.parse(world_path).getroot().find('world')
        boxes = []
        
        for model in world.findall('model'):
            name = model.get('name', '')
            
            # Skip floor, ceiling, and decorative elements
            if any(x in name for x in ['floor', 'ceiling', '_paint', '_rug', '_poster']):
                continue
            
            # Process walls and furniture
            for link in model.findall('link'):
                link_pose_elem = link.find('pose')
                if link_pose_elem is not None:
                    link_pose = [float(x) for x in link_pose_elem.text.split()]
                    lx, ly, lz = link_pose[:3]
                else:
                    lx, ly, lz = 0, 0, 0
                
                # Check both visual and collision geometry
                for geom_parent in link.findall('visual') + link.findall('collision'):
                    geom = geom_parent.find('geometry/box/size')
                    if geom is not None:
                        size = [float(x) for x in geom.text.split()]
                        w, d, h = size
                        
                        # Bounding box centered at link pose
                        lo = np.array([lx - w/2, ly - d/2, lz - h/2])
                        hi = np.array([lx + w/2, ly + d/2, lz + h/2])
                        boxes.append([lo, hi])
                        break  # One box per link
        
        return np.array(boxes) if boxes else np.zeros((0, 2, 3))
    
    def _select_room(self, region):
        """Select a region for planning."""
        if region not in self.regions:
            raise ValueError(f'unknown region: {region}')
        self.region = int(region)
        self.pilot = self.ids == self.region
        self.free = self.pilot & ~self.occupied
        
        edge = np.array(self.regions[self.region]['bounds'])
        nearby = ((self.boxes[:, 1, :2] >= edge[0]) & (self.boxes[:, 0, :2] <= edge[1])).all(1)
        self.local_boxes = self.boxes[nearby]
    
    def for_region(self, region):
        """Share immutable world geometry, selecting masks for one room."""
        room = copy(self)
        room.cfg = {**self.cfg, 'region': region}
        room._select_room(region)
        return room
    
    def region_at(self, xy):
        """Return the region ID containing the given xy point, or None."""
        xy = np.asarray(xy)[:2]
        for rid, info in self.regions.items():
            lo, hi = info['bounds']
            if np.all(xy >= lo) and np.all(xy < hi):
                return rid
        return None
    
    def index_at(self, xyz):
        """Return the grid index for a given xyz point."""
        x, y, z = xyz
        ij = np.floor((np.array([x, y]) - self.origin) / self.step).astype(int)
        k = np.flatnonzero((self.layers[:, 0] <= z) & (z < self.layers[:, 1]))
        if not len(k) or any(ij < 0) or any(ij >= self.shape):
            return None
        return tuple(map(int, (*ij, k[0])))
