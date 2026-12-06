"""Simulation cleanup also stops children that left the launcher's process group (gz sim server)."""

from __future__ import annotations

import subprocess
import time

from keybord_control.simulation import _terminate_process_group, descendants, stop_escaped


def test_child_in_its_own_session_is_stopped_even_if_it_ignores_sigterm() -> None:
    # The child moves to its own session (as gz sim's server leaves the launcher's group) and ignores
    # SIGTERM (as a hung Gazebo server does); killing the launcher's group alone left it running.
    launcher = subprocess.Popen(
        ["sh", "-c", "setsid sh -c 'trap \"\" TERM INT; while :; do sleep 0.2; done' & sleep 30"],
        start_new_session=True)
    try:
        deadline = time.monotonic() + 5
        snapshot = []
        while time.monotonic() < deadline and len(snapshot) < 2:
            snapshot = descendants(launcher.pid)
            time.sleep(0.1)
        assert snapshot, "test child did not start"
        _terminate_process_group(launcher, timeout=1.0)
        survivors = stop_escaped(snapshot, timeout=1.0)
        assert survivors                                   # it really had escaped the group kill
        time.sleep(0.3)
        assert not any(_alive(pid) for pid, _ in snapshot)
    finally:
        if launcher.poll() is None:
            launcher.kill()


def _alive(pid: int) -> bool:
    try:
        with open(f"/proc/{pid}/stat") as handle:
            return handle.read().rsplit(")", 1)[1].split()[0] != "Z"
    except OSError:
        return False
