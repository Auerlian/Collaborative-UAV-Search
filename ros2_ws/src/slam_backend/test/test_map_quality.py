"""The map scorer measures distances to the real SDF geometry correctly."""

import numpy as np

from scipy.spatial.transform import Rotation
from slam_backend.map_quality import score_cells, score_poses, World, world_from_map

SDF = """<sdf version='1.9'><world name='w'>
  <model name='ground'><static>true</static><link name='l'><collision name='c'>
    <geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>
  </collision></link></model>
  <model name='wall'><static>true</static><pose>5 0 0 0 0 1.5708</pose><link name='l'>
    <collision name='c'><pose>0 0 1.5 0 0 0</pose>
    <geometry><box><size>4 0.2 3</size></box></geometry>
    </collision></link></model>
</world></sdf>"""


def world(tmp_path):
    path = tmp_path / 'w.sdf'
    path.write_text(SDF)
    return World(path, spacing=0.05)


def test_distances_follow_model_and_collision_poses(tmp_path):
    w = world(tmp_path)
    # The wall is rotated 90 degrees: it spans y in [-2, 2] at x = 5 +- 0.1, z in [0, 3].
    d = w.distance([[4.9, 0.0, 1.5], [4.5, 1.0, 1.5], [5.0, 3.0, 1.5],
                    [2.0, 0.0, 0.0], [2.0, 0.0, -1.0]])
    assert d[0] < 0.03                     # on the wall face
    assert abs(d[1] - 0.4) < 0.03          # 0.4 m in front of it
    assert abs(d[2] - 1.0) < 0.03          # 1 m past its end
    assert d[3] < 1e-9                     # on the ground plane
    assert abs(d[4] - 1.0) < 1e-9          # 1 m below the floor
    assert len(w.walls) and np.allclose(w.walls[:, 0], 5.0, atol=1e-6)


def test_cells_are_split_into_good_and_stray(tmp_path):
    w = world(tmp_path)
    good = [[4.85, y, z] for y in np.arange(-1.9, 2.0, 0.2) for z in np.arange(0.1, 3.0, 0.2)]
    strays = [[2.0, 0.0, 1.5], [2.0, 0.0, -1.0], [2.0, 0.0, 4.5]]
    score = score_cells(w, good + strays)
    assert score['cells'] == len(good) + 3
    assert score['stray_in_rooms'] == 1 and score['stray_below_floor'] == 1
    assert score['stray_above_walls'] == 1
    assert score['wall_coverage'] > 0.95
    assert score_cells(w, good[:10])['wall_coverage'] < 0.2


def test_pose_error_uses_interpolated_truth():
    truth_t = np.array([0.0, 10.0])
    truth = np.array([[0.0, 0.0, 1.0], [10.0, 0.0, 1.0]])
    estimated = [[5.0, 0.3, 1.0], [7.0, 0.0, 1.4], [0, 0, 0]]
    score, times, error = score_poses([5.0, 7.0, 20.0], estimated, truth_t, truth)
    assert score['poses'] == 2             # the sample after the truth ends is ignored
    assert np.allclose(error, [0.3, 0.4])
    assert score['vertical_max_m'] == 0.4


def test_alignment_fits_yaw_and_offset_over_the_whole_path():
    times = np.linspace(0, 100, 201)
    true_xyz = np.column_stack([times / 5, np.sin(times / 10) * 5, np.full(times.size, 1.5)])
    world_map = np.eye(4)
    world_map[:3, :3] = Rotation.from_euler('z', 30, degrees=True).as_matrix()
    world_map[:3, 3] = [2.0, -1.0, 0.25]
    slam_xyz = (true_xyz - world_map[:3, 3]) @ world_map[:3, :3]   # the same path in the map frame
    tilted = Rotation.from_euler('y', 2, degrees=True).as_quat()  # attitude 2 degrees off
    quat = np.tile(tilted, (times.size, 1))
    fitted = world_from_map((times, slam_xyz, quat), (times, true_xyz, quat))
    assert np.allclose(fitted, world_map, atol=1e-9)
