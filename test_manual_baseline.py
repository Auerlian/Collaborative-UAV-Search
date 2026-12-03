"""Checks of the manual baseline's keyboard control and scoring, without ROS: python3 -m pytest test_manual_baseline.py"""
import math
from pathlib import Path

import numpy as np
import pytest

import xml.etree.ElementTree as ET

import manual_pilot as mp
from manual_baseline import (LABELS_TOPIC, MIN_PIXELS, ScoreKeeper, add_check_camera, label_targets, labelled_targets,
                             labels_from_image, target_pixels)

DRONE_SDF = Path(__file__).resolve().parent / 'drones' / 'drone_1.sdf'


# ----- keyboard to PX4 velocity -----
@pytest.mark.parametrize('keys, heading, expected', [
    ({'w'}, 0.0, (0.5, 0.0)),                 # facing north, forward is north
    ({'w'}, math.pi / 2, (0.0, 0.5)),         # facing east, forward is east
    ({'d'}, 0.0, (0.0, 0.5)),                 # facing north, right is east
    ({'a'}, math.pi / 2, (0.5, 0.0)),         # facing east, left is north
    ({'s'}, 0.0, (-0.5, 0.0)),
    ({'w', 's'}, 0.0, (0.0, 0.0)),
])
def test_moves_relative_to_heading(keys, heading, expected):
    north, east, _, _ = mp.command(keys, heading, 1.0)
    assert (north, east) == pytest.approx(expected, abs=1e-9)


def test_diagonal_is_no_faster():
    north, east, _, _ = mp.command({'w', 'd'}, 0.3, 1.0)
    assert math.hypot(north, east) == pytest.approx(mp.SPEED_MPS)


def test_vertical_and_turn_signs():
    assert mp.command({'r'}, 0.0, 1.0)[2] < 0          # NED: up is negative down
    assert mp.command({'f'}, 0.0, 1.0)[2] > 0
    assert mp.command({'q'}, 0.0, 1.0)[3] < 0          # turn left: anticlockwise from above, negative in NED
    assert mp.command({'e'}, 0.0, 1.0)[3] > 0


def test_height_limits():
    assert mp.command({'r'}, 0.0, mp.MAX_ALTITUDE_M)[2] == 0
    assert mp.command({'f'}, 0.0, mp.MIN_ALTITUDE_M)[2] == 0
    assert mp.command({'f'}, 0.0, None)[2] > 0           # no height yet: not limited


def test_nothing_held_is_hover():
    assert mp.command(set(), 1.0, 1.0) == (0.0, 0.0, 0.0, 0.0)


def test_heading_from_quaternion():
    for yaw in (0.0, 0.7, -2.0, math.pi / 2):
        q = [math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)]
        assert mp.yaw_ned(q) == pytest.approx(yaw)


# ----- scoring -----
TRUTH = [{'name': 'target_0', 'label': 1, 'xyz': [3.0, 0.0, 0.0]},
         {'name': 'target_1', 'label': 2, 'xyz': [20.0, 0.0, 0.0]}]


def make_keeper(time_limit=600.0, truth=TRUTH):
    return ScoreKeeper(truth, time_limit)


def fly(keeper, t, x=0.0, y=0.0, yaw=0.0, z=1.15):
    keeper.on_pose(t, x, y, z, yaw)
    keeper.on_tilt(2.0)
    keeper.tick(t, 1000.0 + 2 * t)                       # the simulation runs at half real time


def test_press_finds_a_target_in_view_and_times_from_takeoff():
    keeper = make_keeper(truth=TRUTH[:1])
    fly(keeper, 10.0, z=0.3)                             # on the ground: the clock has not started
    assert keeper.takeoff_t is None
    fly(keeper, 12.0)
    assert keeper.takeoff_t == 12.0
    fly(keeper, 29.6, x=0.5)
    keeper.on_labels(29.6, {1: 400})
    claim = keeper.on_claim(30.0)
    assert claim['result'] == 'found' and claim['targets'] == ['target_0']
    fly(keeper, 30.2, x=0.5)
    record = keeper.record(30.2, 1060.4)
    assert keeper.outcome == 'all found'
    assert record['time_to_all_s'] == pytest.approx(18.0)            # pressed at t = 30, took off at 12
    assert record['found'][0]['t_from_takeoff'] == pytest.approx(18.0)
    assert record['found'][0]['distance_m'] == pytest.approx(math.dist((0.5, 0, 1.15), (3.0, 0, 0.215)), abs=0.01)
    assert record['false_claims'] == 0 and record['claims_count'] == 1
    assert record['real_time_factor'] == pytest.approx(0.5, abs=0.01)
    assert record['path_m'] == pytest.approx(0.5, abs=0.01)


def test_press_with_nothing_in_view_is_a_false_claim():
    keeper = make_keeper()
    fly(keeper, 1.0)
    keeper.on_labels(1.8, {})
    assert keeper.on_claim(2.0)['result'] == 'false'
    assert keeper.record(2.0, 2.0)['false_claims'] == 1 and keeper.status(2.0)['found'] == 0


def test_too_few_pixels_or_too_far_does_not_count():
    keeper = make_keeper()
    fly(keeper, 1.0)
    keeper.on_labels(1.5, {1: MIN_PIXELS - 1})           # target_0 barely showing
    keeper.on_labels(1.6, {2: 500})                      # target_1 plenty of pixels, but 20 m away
    claim = keeper.on_claim(1.8)
    assert claim['result'] == 'false' and set(claim['too_small']) == {'target_0', 'target_1'}
    assert 'too small or far' in claim['text']


def test_only_the_last_second_counts():
    keeper = make_keeper()
    fly(keeper, 1.0)
    keeper.on_labels(1.0, {1: 400})
    fly(keeper, 3.0)
    keeper.on_labels(2.8, {})                            # the camera keeps sending frames, empty now
    assert keeper.on_claim(3.0)['result'] == 'false'     # seen two seconds ago: gone from view now
    keeper.on_labels(2.9, {1: 400})
    assert keeper.on_claim(3.0)['result'] == 'found'


def test_a_target_already_found_is_not_counted_twice_or_false():
    keeper = make_keeper()
    fly(keeper, 1.0)
    keeper.on_labels(1.9, {1: 400})
    assert keeper.on_claim(2.0)['result'] == 'found'
    assert keeper.on_claim(2.1)['result'] == 'already found'
    record = keeper.record(2.1, 2.1)
    assert record['found_count'] == 1 and record['false_claims'] == 0


def test_presses_before_takeoff_or_before_any_check_image_are_not_scored():
    keeper = make_keeper()
    fly(keeper, 1.0, z=0.2)
    assert keeper.on_claim(1.0)['result'] == 'ignored'
    fly(keeper, 2.0)
    assert keeper.on_claim(2.0)['result'] == 'no check image'
    assert keeper.record(2.0, 2.0)['claims_count'] == 0


def test_crash_ends_the_run():
    keeper = make_keeper()
    fly(keeper, 1.0)
    for t in (2.0, 2.5, 3.2):
        keeper.on_pose(t, 0.0, 0.0, 1.0, 0.0)
        keeper.on_tilt(80.0)
        keeper.tick(t, t)
    assert keeper.outcome == 'crashed' and 'tipped over' in keeper.crash
    keeper.on_labels(3.9, {1: 400})
    assert keeper.on_claim(4.0)['result'] == 'ignored'  # nothing counts after the end


def test_time_limit_and_pilot_status_hides_truth():
    keeper = make_keeper(time_limit=60.0)
    fly(keeper, 5.0)
    fly(keeper, 64.0)
    assert keeper.outcome is None
    fly(keeper, 65.0)
    assert keeper.outcome == 'time limit'
    status = keeper.status(70.0)
    assert status['t'] == 60.0 and status['found'] == 0 and status['total'] == 2
    assert 'xyz' not in str(status) and 'target_0' not in str(status)


# ----- world and drone set-up -----
WORLD = """<?xml version='1.0'?>
<sdf version="1.9"><world name="w">
  <model name="wall_0"><pose>0 0 0 0 0 0</pose></model>
  <model name="target_0"><pose>1 2 0.1 0 0 0</pose></model>
  <model name="target_1"><pose>3 4 0 0 0 1</pose></model>
</world></sdf>"""


def test_label_targets_gives_each_target_its_own_label(tmp_path):
    world = tmp_path / 'world.sdf'
    world.write_text(WORLD)
    truth = label_targets(world)
    assert [(t['name'], t['label']) for t in truth] == [('target_0', 1), ('target_1', 2)]
    assert truth[0]['xyz'] == [1.0, 2.0, 0.1]
    label_targets(world)                                 # labelling twice does not add a second plugin
    assert world.read_text().count('gz-sim-label-system') == 2
    assert labelled_targets(world) == [dict(t, xyz=[float(v) for v in t['xyz']]) for t in truth]


def test_check_camera_matches_the_drone_camera(tmp_path):
    out = tmp_path / 'drone_1.sdf'
    add_check_camera(DRONE_SDF, out)
    model = ET.parse(out).getroot()
    rgb = model.find(".//sensor[@name='rgbcam']")
    check = model.find(".//sensor[@name='target_check']")
    assert check.get('type') == 'segmentation' and check.findtext('camera/segmentation_type') == 'semantic'
    assert check.findtext('pose') == rgb.findtext('pose')
    assert check.findtext('camera/horizontal_fov') == rgb.findtext('camera/horizontal_fov')
    assert check.findtext('topic') + '/labels_map' == LABELS_TOPIC


def test_label_map_decoding():
    labels = np.zeros((4, 6), np.uint8)
    labels[1:3, 2:4] = 2
    labels[0, 0] = 1
    pixels = np.repeat(labels[:, :, None], 3, axis=2)
    msg = type('Msg', (), {'width': 6, 'height': 4, 'step': 20,     # rows padded to 20 bytes
                           'data': np.pad(pixels.reshape(4, 18), ((0, 0), (0, 2))).tobytes()})
    assert target_pixels(labels_from_image(msg)) == {1: 1, 2: 4}


def test_sim_speed():
    assert mp.sim_speed([(100.0, 10.0)]) is None
    assert mp.sim_speed([(100.0, 10.0), (110.0, 12.0)]) == pytest.approx(0.2)
