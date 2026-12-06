"""Generated SDF provenance and launch-path contracts."""
from dataclasses import asdict
import hashlib

import generate_world as gw

from keybord_control.simulation import _world_information
from main import build_parser
from mission_planner.generated_region_map import GeneratedRegionMap


def four_room_world(path):
    settings = gw.Settings(width=9, depth=7, min_room=3, max_room=6,
                           split_chance=.25, corridor_chance=0, detail='basic')
    rooms, kinds, walls, doors, furniture, targets, spawns, decor, _ = gw.generate(4, settings, False)
    assert len(rooms) == 4
    tree = gw.build_sdf(rooms, kinds, walls, doors, furniture, targets, spawns, decor,
                        settings, 'generated_world')
    with path.open('w', encoding='utf-8') as stream:
        stream.write("<?xml version='1.0' encoding='UTF-8'?>\n")
        options = ' '.join(f'{key}={value}' for key, value in asdict(settings).items())
        stream.write(f'<!-- generate_world.py v{gw.GENERATOR_VERSION}: seed=4 {options} -->\n')
        tree.write(stream, encoding='unicode')
    return path


def test_run_parser_accepts_an_explicit_generated_sdf(tmp_path):
    world = tmp_path / 'small.sdf'
    args = build_parser().parse_args(['run', '--scene', 'generated', '--world-file', str(world)])
    assert args.world_file == world


def test_four_room_world_reconstructs_from_provenance_and_reports_seed(tmp_path):
    world = four_room_world(tmp_path / 'small.sdf')
    region_map = GeneratedRegionMap.from_world(world)
    assert len(region_map.regions) == 4
    assert region_map.region in region_map.regions
    assert region_map.region_at(region_map.spawn) == region_map.region

    launch = _world_information('generated', world, world)
    assert launch['seed'] == 4
    assert launch['source_sha256'] == hashlib.sha256(world.read_bytes()).hexdigest()


def mapping_accepts(cfg, info):
    """Run the mapping node's own run_info check against a config, without starting ROS."""
    import json
    from types import SimpleNamespace
    import pytest
    node = pytest.importorskip('target_mapping.node', reason='needs the mapping node environment (.venv-yolo)')
    pilot = SimpleNamespace(cfg=cfg, current_run=None, samples=[], tracks={}, path=[])
    node.Pilot.runinfo(pilot, SimpleNamespace(data=json.dumps(info)))
    return pilot.current_run == info['run_id']


def test_generated_mapping_config_accepts_the_generated_run(tmp_path):
    # Without this config the mapping node drops every pose of a generated run (pose_rx 0),
    # so the planner never gets an exposure and the coverage tiles never turn green.
    import json
    from keybord_control.common import PROJECT_ROOT
    from keybord_control.run_manager import generated_mapping_config
    world = four_room_world(tmp_path / 'small.sdf')
    path = generated_mapping_config(tmp_path, world)
    cfg = json.loads(path.read_text())
    assert path == tmp_path / 'target_mapping.generated.json'
    assert cfg['debug_frame'] == 'map'
    assert cfg['world_sha256'] == hashlib.sha256(world.read_bytes()).hexdigest()
    info = {'run_id': 'run_test', 'pose_source': 'gazebo_ground_truth',
            'world': _world_information('generated', world, world)}
    assert cfg['camera_pose_xyz_rpy'] == info['world']['fixed_camera']['pose_xyz_rpy']
    assert cfg['camera_mount_rpy'] == cfg['camera_pose_xyz_rpy'][3:]
    assert mapping_accepts(cfg, info)
    ma52 = json.loads((PROJECT_ROOT / 'target_mapping/config.json').read_text())
    assert not mapping_accepts(ma52, info)


def test_generated_rviz_layout_centres_on_the_spawn(tmp_path):
    # The shared layout looks at MA52's (-5.5, -4.6); a generated room ended up in a corner of RViz.
    import xml.etree.ElementTree as ET
    import yaml
    from keybord_control.run_manager import generated_rviz_layout
    world = four_room_world(tmp_path / 'small.sdf')
    pose = ET.parse(world).getroot().find("world/frame[@name='drone_spawn_0']").findtext('pose').split()
    layout = yaml.safe_load(generated_rviz_layout(tmp_path, world).read_text())
    focal = layout['Visualization Manager']['Views']['Current']['Focal Point']
    assert (round(focal['X'], 2), round(focal['Y'], 2)) == (round(float(pose[0]), 2), round(float(pose[1]), 2))
    assert layout['Visualization Manager']['Global Options']['Fixed Frame'] == 'map'
    assert layout['Visualization Manager']['Tools']
