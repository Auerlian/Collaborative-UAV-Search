"""The inference worker keeps its native thread pools small so the simulator and supervisor keep up."""

from __future__ import annotations

from keybord_control.yolo_detector import INFERENCE_THREADS, worker_environment


def test_worker_thread_pools_are_capped() -> None:
    env = worker_environment({"PATH": "/usr/bin"})
    for name in ("OMP_NUM_THREADS", "MKL_NUM_THREADS", "OPENBLAS_NUM_THREADS", "NUMEXPR_NUM_THREADS"):
        assert env[name] == str(INFERENCE_THREADS)
    assert env["OMP_WAIT_POLICY"] == "PASSIVE"
    assert env["PATH"] == "/usr/bin"


def test_user_settings_win() -> None:
    env = worker_environment({"OMP_NUM_THREADS": "6"})
    assert env["OMP_NUM_THREADS"] == "6"
