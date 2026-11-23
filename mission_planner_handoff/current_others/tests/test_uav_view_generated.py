"""RViz draws the drone in generated-world room searches too, with the run's own camera mount."""

from __future__ import annotations

from target_mapping.uav_3d import accepted_camera

MA52 = "45cf09705b165ffbd2c4fabf21e9ff70fa38fdd8aa28203aaa44fc94b1d74c5e"


def run(selection: str, sha: str, pose: list[float], source: str = "gazebo_ground_truth") -> dict:
    return {"pose_source": source, "world": {"selection": selection, "source_sha256": sha,
                                             "fixed_camera": {"pose_xyz_rpy": pose}}}


def test_generated_runs_use_their_own_pitched_camera() -> None:
    # 2026-11-23 ThinkBook: view.sh skipped uav_3d for generated worlds, so RViz never showed the drone.
    pitched = [0.2, 0.0, -0.02, 0.0, 0.35, 0.0]
    assert accepted_camera(run("generated", "abc", pitched), MA52, generated=True) == ([0.2, 0.0, -0.02], [0.0, 0.35, 0.0])
    assert accepted_camera(run("ma52", MA52, pitched), MA52, generated=True) is None
    assert accepted_camera(run("generated", "abc", pitched, source="slam"), MA52, generated=True) is None


def test_ma52_runs_keep_their_strict_checks() -> None:
    level = [0.2, 0.0, -0.02, 0.0, 0.0, 0.0]
    assert accepted_camera(run("ma52", MA52, level), MA52) == ([0.2, 0.0, -0.02], [0.0, 0.0, 0.0])
    assert accepted_camera(run("ma52", "other", level), MA52) is None
    assert accepted_camera(run("generated", "abc", [0.2, 0.0, -0.02, 0.0, 0.35, 0.0]), MA52) is None
    assert accepted_camera({"world": {}}, MA52) is None
