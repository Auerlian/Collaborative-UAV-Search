"""Keyframes reach OctoMap even when SLAM starts publishing before octomap_server subscribes."""
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

backend = pytest.importorskip('slam_backend.backend_node')  # needs rclpy and gtsam (the ROS machine)
Node = next(c for c in vars(backend).values() if isinstance(c, type) and hasattr(c, 'send_or_hold_keyframe'))


def test_keyframes_wait_for_the_octomap_subscriber():
    # 2026-11-22 lab VM: keyframe 0 was published before octomap_server subscribed and was lost; the
    # hovering drone made no more keyframes, so drone_flight rejected every goal for lack of a map.
    sent = []
    node = SimpleNamespace(_octomap_waiting=[], octomap_cloud_pub=Mock(), next_octomap_stamp=lambda: 'stamp',
                           send_keyframe_to_octomap=lambda kf, stamp: sent.append(kf))
    node.octomap_cloud_pub.get_subscription_count.return_value = 0
    Node.send_or_hold_keyframe(node, 'kf0')
    Node.send_or_hold_keyframe(node, 'kf1')
    Node._flush_waiting_octomap(node)
    assert sent == [] and node._octomap_waiting == ['kf0', 'kf1']
    node.octomap_cloud_pub.get_subscription_count.return_value = 1
    Node._flush_waiting_octomap(node)
    assert sent == ['kf0', 'kf1'] and node._octomap_waiting == []
    Node.send_or_hold_keyframe(node, 'kf2')
    assert sent == ['kf0', 'kf1', 'kf2']
