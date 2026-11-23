"""A drone whose SLAM odometry diverges is kept out of the shared map, and its last seconds too."""

import numpy as np
from scipy.spatial.transform import Rotation
from slam_backend.backend_node import implausible_attitude, implausible_motion, MapGate


def pose(roll_deg=0.0, pitch_deg=0.0, yaw_deg=30.0, xyz=(0.0, 0.0, 1.5)):
    T = np.eye(4)
    angles = [roll_deg, pitch_deg, yaw_deg]
    T[:3, :3] = Rotation.from_euler('xyz', angles, degrees=True).as_matrix()
    T[:3, 3] = xyz
    return T


def test_upside_down_or_steeply_tilted_odometry_is_rejected():
    # Gazebo deploy 2026-11-23: KISS-ICP said roll -146 and -170 deg for drones PX4 flew level.
    assert implausible_attitude(pose(-146.0)) > 140
    assert implausible_attitude(pose(10.0, 40.0)) > 30
    for roll, pitch in ((0, 0), (12, -8), (-20, 10), (0, 25)):
        assert implausible_attitude(pose(roll, pitch)) is None


def test_jumps_and_spins_faster_than_a_drone_flies_are_rejected():
    # The same deploy: keyframes 0.3 s apart jumping 1.8 m and turning 56 deg.
    assert 'moved' in implausible_motion((10.0, pose()), (10.3, pose(xyz=(1.8, 0.0, 1.5))))
    assert 'turned' in implausible_motion((10.0, pose(yaw_deg=0)), (10.3, pose(yaw_deg=56)))
    # 1 m in 3 s, and a slow turn
    assert implausible_motion((10.0, pose()), (13.0, pose(xyz=(1.0, 0.0, 1.5)))) is None
    assert implausible_motion((10.0, pose(yaw_deg=0)), (12.0, pose(yaw_deg=60))) is None


def test_the_gate_holds_insertions_and_drops_a_diverged_robots_last_seconds():
    gate = MapGate(delay_s=4.0)
    for t in range(0, 20):
        gate.hold('drone1', t, ('scan', 'drone1', t))
        gate.hold('drone2', t, ('scan', 'drone2', t))
    assert gate.release(3.0) == []           # nothing is older than the delay yet
    first = gate.release(10.0)
    assert ('scan', 'drone2', 6) in first and ('scan', 'drone2', 7) not in first
    gate.quarantine('drone2', 12.0)          # drone2 found diverged at t = 12 s
    later = gate.release(30.0)
    assert {item[2] for item in later if item[1] == 'drone1'} == set(range(7, 20))
    # from 8 s on is within 4 s of the divergence
    assert {item[2] for item in later if item[1] == 'drone2'} == {7}
    assert gate.tainted('drone2', 8.0) and not gate.tainted('drone2', 7.9)
    assert not gate.tainted('drone1', 15.0)
