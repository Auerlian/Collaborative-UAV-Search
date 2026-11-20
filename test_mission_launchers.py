"""Checks for the Mission Control launch glue. Run: python3 -m unittest test_mission_launchers"""
from __future__ import annotations

import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
from threading import Thread
import time
import unittest
from unittest import mock
from urllib.error import HTTPError
from urllib.request import Request, urlopen

import mission_launchers as ml
from mission_server import make_server

SIGINT_AWARE = """
import signal, sys, time
def stop(*_):
    print('graceful stop', flush=True); sys.exit(0)
signal.signal(signal.SIGINT, stop)
print('demo READY', flush=True)
while True:
    time.sleep(0.05)
"""


def fake_demo(name: str, simulator: bool = True, script: str = SIGINT_AWARE, ready: str | None = "READY") -> dict:
    def plan(action, options, runs):
        ml.only(options, {"x"})
        return {"steps": [ml.Step("main", [sys.executable, "-c", script], stop_timeout_s=5)], "simulator": simulator, "record": {}}
    spec = {"title": name, "owner": "test", "plan": plan, "checks": lambda action, options: [ml.Check("always", True, "ok")],
            "actions": ["start"]}
    if ready:
        spec["ready"] = ready
    return spec


def wait_for(manager, demo, states, timeout=10):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        launch = manager._refresh(manager.launches.get(demo))
        if launch and launch.state in states:
            return launch
        time.sleep(0.05)
    raise AssertionError(f"{demo} did not reach {states}; now {launch.state if launch else None}")


class LaunchGlueTests(unittest.TestCase):
    def setUp(self):
        self.temp = TemporaryDirectory()
        self.runs = Path(self.temp.name)

    def tearDown(self):
        self.temp.cleanup()

    def test_every_demo_reports_its_prerequisites(self):
        status = ml.LaunchManager(self.runs).status()
        self.assertEqual(set(status), {"world", "vision", "search", "slam", "px4", "combined"})
        for name, entry in status.items():
            self.assertTrue(entry["checks"], name)
            for check in entry["checks"]:
                self.assertEqual(set(check), {"name", "ok", "detail", "fix"})
                if not check["ok"] and check["name"] != "Plan-only alternative":
                    self.assertTrue(check["fix"], f"{name}: {check['name']} has no fix")
        self.assertTrue(status["world"]["ready"])  # Pure Python, no ROS needed.
        self.assertEqual(status["vision"]["model_scope"]["classes"], {"0": "game_figure"})
        self.assertEqual(status["search"]["sources"]["pose_source"], "gazebo_ground_truth")
        self.assertEqual(status["search"]["sources"]["map_source"], "sdf_debug")
        names = [c["name"] for c in status["vision"]["checks"]]
        self.assertIn("Checkpoint `best_optimized.pt`", names)
        self.assertIn("MA52 scene", names)
        self.assertIn("combined mission runner", status["combined"]["gap"])

    def test_world_preview_is_the_generator_output(self):
        import generate_world as gw
        first = ml.world_preview({"seed_mode": "explicit", "seed": 4242})
        rooms = gw.generate(4242, gw.Settings(), False)[0]
        self.assertEqual(len(first["rooms"]), len(rooms))
        self.assertEqual(first, ml.world_preview({"seed_mode": "explicit", "seed": 4242}))
        random = ml.world_preview({"seed_mode": "random"})
        self.assertEqual(random["seed_mode"], "random")
        self.assertTrue(0 <= random["seed"] < 100000)
        for bad in ({"seed_mode": "explicit", "seed": -1}, {"seed_mode": "explicit", "seed": True}, {"code": "x"},
                    {"detail": "ultra"}, {"width": "20"}, {"seed_mode": "guess"}):
            with self.assertRaises(ml.LaunchError):
                ml.world_preview(bad)

    def test_generate_world_records_resolved_seed_and_file(self):
        manager = ml.LaunchManager(self.runs)
        launch = manager.start("world", "generate", {"seed_mode": "random", "no_furniture": True})
        seed = launch["record"]["seed"]
        wait_for(manager, "world", {"finished"})
        log = manager.log("world", None)
        self.assertEqual(log["result"]["seed"], seed)
        self.assertTrue(Path(log["result"]["world_file"]).is_file())
        self.assertEqual(Path(log["result"]["world_file"]).name, f"world-seed{seed}.sdf")
        self.assertIn(f"seed={seed}", Path(log["result"]["world_file"]).read_text()[:400])
        saved = json.loads((self.runs / "launches" / launch["id"] / "launch.json").read_text())
        self.assertEqual(saved["record"]["seed"], seed)

    def test_dataset_plan_only_runs_without_gazebo(self):
        manager = ml.LaunchManager(self.runs)
        launch = manager.start("world", "dataset", {"mode": "objects", "count": 2, "scan": 3, "plan_only": True, "assets": ["Sofa"]})
        self.assertFalse(launch["record"]["plan_only"] is False)
        wait_for(manager, "world", {"finished"}, timeout=60)
        text = manager.log("world", None)["logs"]["capture"]
        self.assertIn("Would use", text)
        for bad in ({"count": 0}, {"count": 51}, {"assets": ["Sofa; rm -rf /"]}, {"mode": "people"}, {"assets": "Sofa"}):
            with self.assertRaises(ml.LaunchError):
                manager.start("world", "dataset", {"plan_only": True, **bad})

    def test_unsupported_inputs_are_refused_before_launch(self):
        manager = ml.LaunchManager(self.runs)
        cases = [("world", "view", {"world_file": "../../etc/passwd"}), ("world", "view", {"world_file": "world-seed1.sdf"}),
                 ("world", "explode", {}), ("nope", "start", {}), ("px4", "start", {"px4_dir": ""}),
                 ("px4", "goal", {"x": 1, "y": 1, "z": 9}), ("slam", "start", {"loops": 9}), ("vision", "start", {"weights": "x.pt"}),
                 ("combined", "setup", {"drones": 2})]
        for demo, action, options in cases:
            with self.assertRaises((ml.LaunchError, RuntimeError), msg=f"{demo} {action} {options}"):
                manager.start(demo, action, options)
        self.assertEqual(manager.launches, {})

    def test_missing_prerequisites_block_start_with_the_reason(self):
        manager = ml.LaunchManager(self.runs)
        failing = [ml.Check("ROS 2 Jazzy", False, "missing /opt/ros/jazzy/setup.bash", "sudo apt install ros-jazzy-desktop")]
        with mock.patch.dict(ml.DEMOS["slam"], {"checks": lambda action, options: failing}):
            with self.assertRaises(ml.LaunchError) as error:
                manager.start("slam", "start", {})
        self.assertIn("ROS 2 Jazzy (missing /opt/ros/jazzy/setup.bash)", str(error.exception))

    def test_duplicates_and_simulator_conflicts_are_refused_and_stop_is_graceful(self):
        manager = ml.LaunchManager(self.runs, {"sim_a": fake_demo("Sim A"), "sim_b": fake_demo("Sim B"),
                                               "python": fake_demo("Python demo", simulator=False)})
        manager.start("sim_a", "start", {})
        wait_for(manager, "sim_a", {"running"})
        with self.assertRaises(RuntimeError):
            manager.start("sim_a", "start", {})
        with self.assertRaises(RuntimeError) as conflict:
            manager.start("sim_b", "start", {})
        self.assertIn("Sim A is using Gazebo/ROS", str(conflict.exception))
        manager.start("python", "start", {})  # A non-simulator demo can run beside it.
        wait_for(manager, "python", {"running"})
        manager.stop("sim_a")
        launch = wait_for(manager, "sim_a", {"stopped"})
        self.assertEqual(launch.exit_codes["main"], 0)
        self.assertIn("graceful stop", manager.log("sim_a", None)["logs"]["main"])
        manager.start("sim_b", "start", {})  # The simulator slot is free again.
        wait_for(manager, "sim_b", {"running"})
        manager.stop_all()
        wait_for(manager, "sim_b", {"stopped"})
        wait_for(manager, "python", {"stopped"})
        with self.assertRaises(RuntimeError):
            manager.stop("sim_b")

    def test_failures_are_reported(self):
        manager = ml.LaunchManager(self.runs, {"bad": fake_demo("Bad", script="import sys; print('boom'); sys.exit(3)", ready=None)})
        manager.start("bad", "start", {})
        launch = wait_for(manager, "bad", {"failed"})
        self.assertIn("main exited with 3", launch.detail)
        self.assertIn("boom", manager.log("bad", None)["logs"]["main"])

    def test_ros_steps_source_jazzy_and_the_workspace(self):
        step = ml.Step("x", ["ros2", "launch", "pkg", "a b.launch.py", "arg:=$(rm -rf ~)"], ros=True)
        command = ml.command_for(step)
        self.assertEqual(command[:2], ["bash", "-c"])
        self.assertIn("source /opt/ros/jazzy/setup.bash", command[2])
        self.assertIn("'arg:=$(rm -rf ~)'", command[2])  # Quoted, never expanded.
        slam = ml.slam_plan("start", {}, self.runs)["steps"]
        self.assertIn("publish_gt_tf:=false", slam[0].argv)
        self.assertEqual(slam[2].argv[:3], ["rviz2", "-d", str(ml.SLAM_RVIZ)])
        self.assertTrue(ml.SLAM_RVIZ.is_file())
        plan = ml.px4_plan("goal", {"x": 1.5, "y": -2, "z": 1}, self.runs)
        self.assertEqual(plan["steps"][0].argv[-2:], ["{x: 1.5, y: -2.0, z: 1.0}", "--feedback"])

    def test_results_are_read_from_the_demo_outputs(self):
        sample = """Waiting for an action server to become available...
Sending goal:
     x: 2.0
Goal accepted with ID: 1a2b
Feedback:
    current_x: 0.5
current_y: 0.25
current_z: 1.0
Feedback:
    current_x: 1.9
current_y: 1.95
current_z: 1.0
Result:
    result: Goal reached successfully.
Goal finished with status: SUCCEEDED
"""
        result = ml.px4_goal_result(sample)
        self.assertEqual(result["outcome"], "reached")
        self.assertEqual(result["feedback"][-1], [1.9, 1.95, 1.0])
        self.assertEqual(result["status"], "SUCCEEDED")
        blocked = ml.px4_goal_result("Goal accepted\nResult:\n    result: Goal aborted due to being blocked.\nGoal finished with status: ABORTED\n")
        self.assertEqual(blocked["outcome"], "blocked")
        planner = self.runs / "planner"
        out = planner / "mission_planner" / "outputs" / "search_20261120T000000Z_ab12"
        out.mkdir(parents=True)
        (out / "lifecycle.jsonl").write_text('{"stage": "PREFLIGHT"}\n{"stage": "MANUAL READY"}\n')
        (out / "status_events.jsonl").write_text('{"state": "SEARCH_COMPLETE", "coverage": 0.97, "region_id": 0, "map_source": "sdf_debug", "frame_id": "gazebo_world_debug"}\n')
        with mock.patch.object(ml, "PLANNER", planner), mock.patch.object(ml, "ROOT", self.runs):
            found = ml.search_result(time.time() - 1)
        self.assertEqual(found["state"], "SEARCH_COMPLETE")
        self.assertEqual(found["stages"], ["PREFLIGHT", "MANUAL READY"])
        self.assertAlmostEqual(found["coverage"], 0.97)


class LaunchEndpointTests(unittest.TestCase):
    def setUp(self):
        self.temp = TemporaryDirectory()
        self.server = make_server(0, Path(self.temp.name))
        self.thread = Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()
        self.url = f"http://127.0.0.1:{self.server.server_port}"

    def tearDown(self):
        self.server.launches.stop_all()
        self.server.shutdown()
        self.server.server_close()
        self.thread.join()
        self.temp.cleanup()

    def call(self, path, data=None, token=True):
        headers = {"Content-Type": "application/json"}
        if token:
            headers["X-Lab-Token"] = self.server.token
        body = None if data is None else json.dumps(data).encode()
        try:
            with urlopen(Request(self.url + path, data=body, headers=headers), timeout=10) as response:
                return response.status, json.load(response)
        except HTTPError as error:
            return error.code, json.load(error)

    def test_demo_api(self):
        code, demos = self.call("/api/demos")
        self.assertEqual(code, 200)
        self.assertIn("px4", demos)
        self.assertEqual(self.call("/api/world/preview", {"options": {"seed_mode": "explicit", "seed": 7}})[1]["seed"], 7)
        self.assertEqual(self.call("/api/world/preview", {"options": {"seed": "7"}}, token=False)[0], 403)
        code, launch = self.call("/api/demos/world/start", {"action": "generate", "options": {"seed_mode": "explicit", "seed": 11, "no_furniture": True}})
        self.assertEqual((code, launch["record"]["seed"]), (202, 11))
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline:
            code, log = self.call("/api/demos/world/log")
            if log["launch"]["state"] == "finished":
                break
            time.sleep(0.1)
        self.assertEqual(log["result"]["seed"], 11)
        self.assertEqual(self.call("/api/demos/world/stop", {})[0], 409)
        self.assertEqual(self.call("/api/demos/nope/start", {"action": "start"})[0], 404)
        self.assertEqual(self.call("/api/demos/world/start", {"action": "generate", "options": {"seed_mode": "explicit", "seed": -4}})[0], 400)
        self.assertEqual(self.call("/api/demos/world/start", {"action": 3})[0], 400)
        self.assertEqual(self.call("/api/demos/vision/log")[0], 400)  # Not launched in this session.
        self.assertEqual(self.call("/api/combined")[1], [])


if __name__ == "__main__":
    unittest.main()
