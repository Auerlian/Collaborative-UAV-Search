"""Prepare and audit the supplied 52-person scene without changing its package."""
from __future__ import annotations

import hashlib
import json
import math
import re
from pathlib import Path
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET

from .common import PROJECT_ROOT

SCENE_ROOT = PROJECT_ROOT / 'Ma_EnvGen_52People_20261115'
SCENE_WORLD = SCENE_ROOT / 'scene/world.template.sdf'
AUDITED_WORLD_SHA256 = '45cf09705b165ffbd2c4fabf21e9ff70fa38fdd8aa28203aaa44fc94b1d74c5e'
AUDITED_CHECKSUMS_SHA256 = 'ebcc021bf3ab383ce8908ccf2bea790215a710566e263c71894cf01814aebc6d'


def prepare_ma52_scene(folder: Path, drones: int) -> tuple[Path, dict]:
    if drones != 1:
        raise ValueError('Only one drone has been verified in MA52. Use --drones 1.')
    if hashlib.sha256(SCENE_WORLD.read_bytes()).hexdigest() != AUDITED_WORLD_SHA256:
        raise ValueError('The MA52 scene template has changed. Revalidate the spawn before launching.')
    checksum_path = SCENE_ROOT / 'checksums.json'
    if hashlib.sha256(checksum_path.read_bytes()).hexdigest() != AUDITED_CHECKSUMS_SHA256:
        raise ValueError('The MA52 asset manifest has changed. Revalidate the spawn before launching.')
    checks = json.loads(checksum_path.read_text(encoding='utf-8'))
    for relative, expected in checks.items():
        path = (SCENE_ROOT / relative).resolve()
        if not path.is_relative_to(SCENE_ROOT.resolve()) or not path.is_file():
            raise ValueError(f'Missing MA52 asset or path outside the scene directory: {relative}')
        if hashlib.sha256(path.read_bytes()).hexdigest() != expected:
            raise ValueError(f'MA52 asset checksum mismatch: {relative}')
    shadow = folder / 'ma52_scene'
    shutil.copytree(SCENE_ROOT, shadow, ignore=shutil.ignore_patterns('.runtime', '__pycache__'))
    done = subprocess.run([sys.executable, str(shadow / 'prepare.py'), '--check-sdf'],
                          text=True, capture_output=True)
    if done.returncode:
        validation = shadow / '.runtime/sdf_validation.log'
        detail = validation.read_text(errors='replace') if validation.is_file() else done.stderr
        raise RuntimeError(f'MA52 scene preparation failed ({done.returncode}): {detail[-4000:]}')
    print(done.stdout.strip(), flush=True)
    world_path = shadow / '.runtime/world.sdf'
    world = ET.parse(world_path).getroot().find('world')
    if world is None:
        raise ValueError('The MA52 SDF has no world element')
    names = [m.get('name', '') for m in world.findall('model')]
    names += [m.findtext('name', '') for m in world.findall('include')]
    humans = [n for n in names if n.startswith('human_')]
    rooms = sorted({int(m.group(1)) for name in names if (m := re.fullmatch(r'room_(\d+)_floor', name))})
    if len(humans) != 52 or len(set(humans)) != 52 or rooms != list(range(17)) or any(n.startswith('drone_') for n in names):
        raise ValueError('MA52 figure count or drone configuration differs from the expected scene. Launch refused.')
    spawn = world.find("frame[@name='drone_spawn_0']")
    if spawn is None or spawn.findtext('pose') != '-7.650 -5.900 0.06 0 0 0.0000':
        raise ValueError('The MA52 spawn has changed. Revalidate collision clearance before launching.')
    # The checksum-locked scene was audited against all 275 collision AABBs,
    # incl. 5 m conservative bounds for the three remote DAE backpacks.
    # The swept 0.385*sqrt(2) m radius covers the yawed body + 0.15 m margin.
    provenance = json.loads((shadow / 'provenance/original_import_status.json').read_text())
    audit = {'scene_package':str(SCENE_ROOT), 'source_world':str(SCENE_WORLD),
             'world_name':world.get('name'), 'verified_package_files':len(checks),
             'sdf_version':ET.parse(world_path).getroot().get('version'),
             'regions':len(rooms), 'room_ids':rooms, 'human_count':len(humans), 'human_ids':humans,
             'fuel_includes':len(world.findall('include')),
             'seed':provenance['seed'],
             'reported_furniture_and_objects':provenance['furniture_and_props'],
             'reported_decorations':provenance['decorations'],
             'source_has_drone':False, 'validated_spawn_xyz_rpy':[-7.65,-5.9,.06,0,0,0],
             'spawn_source':'original drone_spawn_0, unchanged',
             'takeoff_clearance':{'collision_aabbs':275,'body_collision_size_m':[.47,.47,.11],
                'horizontal_margin_m':.15,'vertical_margin_m':.03,'all_yaw_square_half_extent_m':.385*math.sqrt(2),
                'shaft_z_m':[.0,1.54],'collisions':[],
                'evidence':str(PROJECT_ROOT/'current_others/logs/ma52_integration_20261115/spawn_geometry.log'),
                'scope':'checksum-locked scene; conservative local takeoff shaft, not a flight route guarantee'},
             'runtime_shadow':str(shadow), 'resource_roots':[str(shadow/'.runtime/models')],
             'people_and_furniture_poses_changed':False}
    return world_path, audit
