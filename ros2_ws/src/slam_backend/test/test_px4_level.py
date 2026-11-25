"""Map scans take PX4's roll and pitch: KISS-ICP's attitude drifts with the light lidar."""

import numpy as np
from scipy.spatial.transform import Rotation
from slam_backend.backend_node import level_pose, px4_roll_pitch, tilt_between


def px4_q(roll_deg, pitch_deg, yaw_deg):
    """PX4 attitude quaternion (w, x, y, z), body FRD to NED, from ZYX angles."""
    x, y, z, w = Rotation.from_euler('ZYX', [yaw_deg, pitch_deg, roll_deg], degrees=True).as_quat()
    return [w, x, y, z]


def test_px4_attitude_converts_to_the_slam_frames():
    for yaw in (0.0, 90.0, -135.0):
        roll, pitch = np.degrees(px4_roll_pitch(px4_q(0.0, 0.0, yaw)))
        assert abs(roll) < 1e-6 and abs(pitch) < 1e-6
        roll, pitch = np.degrees(px4_roll_pitch(px4_q(10.0, 5.0, yaw)))
        # right side down is +roll in both; nose up is +pitch in FRD and -pitch in FLU
        assert abs(roll - 10.0) < 1e-6 and abs(pitch + 5.0) < 1e-6


def test_a_drifted_slam_attitude_is_levelled_keeping_position_and_yaw():
    pose = np.eye(4)
    pose[:3, :3] = Rotation.from_euler('ZYX', [30.0, 4.0, 17.0], degrees=True).as_matrix()
    pose[:3, 3] = [2.0, 3.0, 1.4]
    levelled = level_pose(pose, (0.0, 0.0))
    yaw, pitch, roll = Rotation.from_matrix(levelled[:3, :3]).as_euler('ZYX', degrees=True)
    assert abs(yaw - 30.0) < 1e-6 and abs(pitch) < 1e-6 and abs(roll) < 1e-6
    assert np.allclose(levelled[:3, 3], [2.0, 3.0, 1.4])
    assert level_pose(pose, None) is pose
    assert abs(tilt_between(pose[:3, :3], (0.0, 0.0)) - 17.4) < 0.5


def test_a_drone_tipping_over_is_quarantined_from_its_px4_attitude():
    from types import SimpleNamespace
    from slam_backend.backend_node import SlamBackendNode
    logged = []
    node = SimpleNamespace(
        roll_pitch=lambda robot: np.radians((70.0, 0.0)), px4_attitude={}, latest_map_to_odom={},
        get_logger=lambda: SimpleNamespace(error=logged.append))
    # SLAM says level, PX4 says 70 deg
    assert SlamBackendNode.diverged(node, 'drone2', np.eye(4), 10.0)
    assert 'PX4 attitude tilt 70' in logged[0]
    assert 'drone2' in node.gate.quarantined


def floor_scan(height, n=400, seed=1):
    """Make a levelled base_link scan: floor points `height` below the drone, plus a wall."""
    rng = np.random.default_rng(seed)
    floor = np.c_[rng.uniform(-4, 4, n), rng.uniform(-4, 4, n), np.full(n, -height)]
    wall = np.c_[np.full(n, 3.0), rng.uniform(-4, 4, n), rng.uniform(-height, 1.0, n)]
    return np.vstack([floor, wall])


def test_scan_heights_are_set_by_the_floor_and_gross_errors_quarantine():
    from types import SimpleNamespace
    from slam_backend.backend_node import floor_offset, MapGate, off_px4, px4_map_position
    from slam_backend.backend_node import SlamBackendNode
    assert px4_map_position((10.0, 5.0, 0.1), 2.0, 3.0, -1.2) == (13.0, 7.0, 1.3)   # NED to ENU
    pose = np.eye(4)
    pose[:3, 3] = [13.0, 7.0, 0.5]           # SLAM under-read the takeoff: truly 1.3 m up
    scan = floor_scan(1.3)
    assert abs(floor_offset(pose, scan, 0.0) - 0.8) < 0.01
    assert floor_offset(pose, scan, None) is None
    assert off_px4(pose, (13.0, 7.4, 1.5)) is None                 # PX4 height is not trusted
    assert 'across' in off_px4(pose, (13.0, 7.8, 1.3))             # 0.8 m across: SLAM has drifted
    logged = []
    node = SimpleNamespace(gate=MapGate(), disagree_since={}, floor_z={'drone3': 0.0},
                           get_logger=lambda: SimpleNamespace(error=logged.append))
    place = SlamBackendNode.place_scan
    assert abs(place(node, 'drone3', pose, scan, None, 10.0)[2, 3] - 1.3) < 0.01
    no_floor = scan[(scan[:, 0] > 2.9) & (scan[:, 2] > -1.25)]    # only the wall
    assert abs(place(node, 'drone3', pose, no_floor, None, 12.0)[2, 3] - 1.3) < 0.01   # carried
    assert place(node, 'drone3', pose, no_floor, None, 30.0)[2, 3] == 0.5             # too old
    far = floor_scan(2.5)                                          # 2 m off: misplaced
    assert place(node, 'drone3', pose, far, None, 31.0) is None
    assert place(node, 'drone3', pose, far, None, 32.0) is None and not logged
    assert place(node, 'drone3', pose, far, None, 32.6) is None   # 1.5 s: before its held scans enter the map
    assert node.gate.quarantined == {'drone3': 31.0} and 'drifted' in logged[0]


def test_a_diverged_robots_scans_are_placed_with_the_px4_pose_nearest_their_stamp():
    from slam_backend.backend_node import nearest_pose, px4_rotation
    level = px4_rotation([1.0, 0.0, 0.0, 0.0])          # PX4 level, facing north
    assert np.allclose(level @ [1.0, 0.0, 0.0], [0.0, 1.0, 0.0])   # body forward is map +y (north)
    history = [(10.0, (1.0, 2.0, 1.0), level), (10.2, (1.1, 2.0, 1.0), level),
               (10.4, (1.2, 2.0, 1.0), level)]
    pose = nearest_pose(history, 10.25)
    assert np.allclose(pose[:3, 3], [1.1, 2.0, 1.0]) and np.allclose(pose[:3, :3], level)
    assert nearest_pose(history, 11.0) is None            # no sample near the scan
    assert nearest_pose([], 10.0) is None and nearest_pose([(10.0, (0, 0, 0), None)], 10.0) is None


def test_slam_turned_or_drifted_against_px4_is_held_out_and_px4_heading_is_corrected():
    # Gazebo run 111826: drone3's SLAM drifted to 3 m and 67 deg off while PX4 was within 0.08 m; the 3 m limit
    # let that drift into the shared map. PX4's heading reads ~5.5 deg off the map; a healthy SLAM teaches it.
    from types import SimpleNamespace
    from scipy.spatial.transform import Rotation as R
    from slam_backend.backend_node import (DISAGREE_QUARANTINE_S, MAP_DELAY_S, HeadingOffset, MapGate, SlamBackendNode,
                                           off_px4, yaw_of)
    assert DISAGREE_QUARANTINE_S < MAP_DELAY_S

    def at(x, y, yaw_deg):
        m = np.eye(4)
        m[:3, :3] = R.from_euler('z', yaw_deg, degrees=True).as_matrix()
        m[:3, 3] = (x, y, 1.1)
        return m
    px4 = at(2.0, 3.0, 24.5)                                   # PX4: 5.5 deg under the true 30 deg
    assert off_px4(at(2.05, 3.0, 30.0), px4) is None           # raw: within 20 deg
    assert 'heading' in off_px4(at(2.05, 3.0, 97.0), px4)      # turned 67 deg: drifted
    assert 'heading' in off_px4(at(2.05, 3.0, 42.0), px4, np.radians(5.5))   # 12 deg off once corrected
    logged = []
    node = SimpleNamespace(gate=MapGate(), disagree_since={}, floor_z={}, get_logger=lambda: SimpleNamespace(error=logged.append))
    node.yaw_offset = lambda robot: SlamBackendNode.yaw_offset(node, robot)
    for k in range(HeadingOffset.MIN_SAMPLES):
        assert SlamBackendNode.place_scan(node, 'drone1', at(2.05, 3.0, 30.0), np.zeros((0, 3)), px4, 10.0 + k) is not None
    assert abs(np.degrees(node.yaw_offset('drone1')) - 5.5) < 0.01
    assert abs(np.degrees(node.yaw_offset('drone2')) - 5.5) < 0.01      # the fleet's, until drone2 learns its own
    for t in (20.0, 21.0, 21.6):                                         # drone1 turned 67 deg for 1.6 s
        assert SlamBackendNode.place_scan(node, 'drone1', at(2.05, 3.0, 97.0), np.zeros((0, 3)), px4, t) is None
    assert node.gate.quarantined == {'drone1': 20.0} and 'drifted' in logged[0]
    # A diverged robot's scans are placed with PX4's pose, its heading turned back by the learned offset.
    sent = []
    node.px4_poses = {'drone1': [(30.0, (2.0, 3.0, 1.1), px4[:3, :3])]}
    node._octomap_replay_timer, node._octomap_reset_pending = None, False
    node.octomap_cloud_pub = SimpleNamespace(get_subscription_count=lambda: 1)
    node.place_scan = lambda *a, **k: SlamBackendNode.place_scan(node, *a, **k)
    node.send_points_to_octomap = lambda pose, points, stamp: sent.append(pose)
    node.next_octomap_stamp = lambda: None
    message = SimpleNamespace(robot_id='drone1', downsampled_cloud=None)
    import slam_backend.backend_node as b
    real = b.point_cloud2.read_points_numpy
    b.point_cloud2.read_points_numpy = lambda *a, **k: np.zeros((0, 3))
    try:
        SlamBackendNode._map_scan_from_px4(node, message, 30.0)
    finally:
        b.point_cloud2.read_points_numpy = real
    assert sent and abs(np.degrees(yaw_of(sent[0])) - 30.0) < 0.01
