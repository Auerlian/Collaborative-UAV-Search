"""The backend survives missing, duplicate and failing keyframes instead of dying."""
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest

backend = pytest.importorskip('slam_backend.backend_node')  # needs rclpy and gtsam
gtsam = pytest.importorskip('gtsam')
Node = backend.SlamBackendNode


def test_parent_is_the_newest_earlier_keyframe_in_the_graph():
    ids = {0: 'a', 1: 'b', 2: 'c', 5: 'd'}
    assert backend.odometry_parent(ids, 3, lambda k: True) == 2
    assert backend.odometry_parent(ids, 6, lambda k: k != 5) == 2
    assert backend.odometry_parent(ids, 0, lambda k: True) is None
    assert backend.odometry_parent({}, 4, lambda k: True) is None


def make_node():
    node = Node.__new__(Node)
    node.keyframes = {'drone1': {}, 'drone2': {}, 'drone3': {}}
    node.robot_ids = {'drone1': 'a', 'drone2': 'b', 'drone3': 'c'}
    node.spawn_transforms = {r: np.eye(4) for r in node.keyframes}
    node.prior_noise = gtsam.noiseModel.Diagonal.Sigmas(np.full(6, 1e-4))
    node.odom_noise = gtsam.noiseModel.Diagonal.Sigmas(np.full(6, 0.05))
    node.isam = gtsam.ISAM2()
    node.current_estimate = gtsam.Values()
    node._octomap_reset_pending = False
    node._last_octomap_reset_time = float('-inf')
    node._octomap_replay_timer = None
    node.latest_map_to_odom = {}
    node.map_dirty = False
    node.loop_closure = lambda *a: False
    node.update_global_map = lambda *a: None
    node.publish_global_map = lambda *a: None
    node.publish_optimized_map = lambda *a: None
    node.send_or_hold_keyframe = lambda *a: None
    logger = SimpleNamespace(debug=Mock(), info=Mock(), warn=Mock(), error=Mock())
    node.get_logger = lambda: logger
    return node, logger


def keyframe(robot, kf_id, x):
    pose = SimpleNamespace(position=SimpleNamespace(x=x, y=0.0, z=1.0),
                           orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0))
    return SimpleNamespace(
        robot_id=robot, keyframe_id=kf_id, pose=pose, downsampled_cloud=None,
        scan_key=[0.0] * 20, scan_context=[0.0] * 1200, scan_context_rows=20,
        scan_context_cols=60, header=SimpleNamespace(stamp=SimpleNamespace(sec=1, nanosec=0)))


@pytest.fixture(autouse=True)
def no_cloud_parsing(monkeypatch):
    monkeypatch.setattr(backend.point_cloud2, 'read_points_numpy',
                        lambda *a, **k: np.zeros((0, 3), dtype=np.float32))


def test_a_missing_keyframe_is_bridged_not_fatal():
    node, logger = make_node()
    for kf_id, x in ((0, 0.0), (1, 1.0), (3, 3.0)):     # 2 never arrives
        Node.keyframe_callback(node, keyframe('drone2', kf_id, x))
    key = gtsam.symbol('b', 3)
    assert node.current_estimate.exists(key)
    np.testing.assert_allclose(node.current_estimate.atPose3(key).translation(), [3.0, 0.0, 1.0],
                               atol=1e-3)
    assert 'drone2' in node.latest_map_to_odom
    logger.error.assert_not_called()
    assert any('linked to 1' in c.args[0] for c in logger.warn.call_args_list)


def test_first_keyframe_lost_still_anchors_the_robot():
    node, _ = make_node()
    Node.keyframe_callback(node, keyframe('drone3', 4, 2.0))   # 0..3 lost
    assert node.current_estimate.exists(gtsam.symbol('c', 4))


def test_duplicates_and_unknown_robots_are_ignored():
    node, logger = make_node()
    Node.keyframe_callback(node, keyframe('drone1', 0, 0.0))
    Node.keyframe_callback(node, keyframe('drone1', 0, 5.0))
    Node.keyframe_callback(node, keyframe('drone9', 0, 0.0))
    assert len(node.keyframes['drone1']) == 1
    assert logger.warn.call_count == 2


def test_an_error_drops_that_keyframe_and_the_backend_carries_on():
    node, logger = make_node()
    Node.keyframe_callback(node, keyframe('drone1', 0, 0.0))
    node.loop_closure = Mock(side_effect=RuntimeError('boom'))
    Node.keyframe_callback(node, keyframe('drone1', 1, 1.0))
    logger.error.assert_called_once()
    assert 1 not in node.keyframes['drone1']           # not left half-added
    node.loop_closure = lambda *a: False
    Node.keyframe_callback(node, keyframe('drone1', 2, 2.0))
    assert node.current_estimate.exists(gtsam.symbol('a', 2))
