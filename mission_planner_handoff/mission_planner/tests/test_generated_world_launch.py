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
