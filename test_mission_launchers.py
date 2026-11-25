"""Checks for the Mission Control launch glue. Run: python3 -m unittest test_mission_launchers"""
from __future__ import annotations

import json
import os
from pathlib import Path
import subprocess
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


def fake_demo(name: str, resources=("ros-domain:0",), script: str = SIGINT_AWARE, ready: str | None = "READY") -> dict:
    def plan(action, options, runs):
        ml.only(options, {"x"})
        return {"steps": [ml.Step("main", [sys.executable, "-c", script], stop_timeout_s=5)], "resources": set(resources), "record": {}}
    spec = {"title": name, "owner": "test", "plan": plan, "checks": lambda action, options: [ml.Check("always", True, "ok")],
            "actions": ["start"]}
    if ready:
        spec["ready"] = ready
    return spec


def wait_for(manager, demo, states, timeout=10):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        launch = manager._refresh(manager.find(demo))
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
        self.assertEqual(set(status), {"world", "vision", "search", "search_generated", "slam", "px4", "combined", "policy"})
        for name, entry in ((k, v) for k, v in status.items() if k != "policy"):
            self.assertTrue(entry["checks"], name)
            for check in entry["checks"]:
                self.assertEqual(set(check), {"name", "ok", "detail", "fix"})
                if not check["ok"] and check["name"] != "Plan-only alternative":
                    self.assertTrue(check["fix"], f"{name}: {check['name']} has no fix")
        self.assertTrue(status["world"]["ready"])  # Pure Python, no ROS needed.
        self.assertEqual(status["search"]["sources"]["pose_source"], "gazebo_ground_truth")
        self.assertEqual(status["search"]["sources"]["map_source"], "sdf_debug")
        names = [c["name"] for c in status["vision"]["checks"]]
        # Vision flies MA52 when its scene is provisioned, otherwise the generated world (no extra setup).
        if status["vision"]["scene"] == "ma52":
            self.assertEqual(status["vision"]["model_scope"]["classes"], {"0": "game_figure"})
            self.assertIn("Checkpoint `best_optimized.pt`", names)
            self.assertIn("MA52 scene", names)
        else:
            self.assertEqual(status["vision"]["model_scope"]["classes"], {"0": "target"})
            self.assertIn("Checkpoint `chameleon_best.pt`", names)
            self.assertNotIn("MA52 scene", names)
        with mock.patch.object(ml, "MA52_SCENE", self.runs / "missing.json"):
            plan = ml.vision_plan("start", {}, self.runs)
            self.assertEqual(plan["record"]["scene"], "generated")
            self.assertIn("--scene generated", ml.shell_text(plan["steps"][0]))
            self.assertIn("chameleon_best.pt", ml.shell_text(plan["steps"][0]))
        marker = self.runs / "checksums.json"
        marker.write_text("{}")
        with mock.patch.object(ml, "MA52_SCENE", marker):
            plan = ml.vision_plan("start", {}, self.runs)
            self.assertEqual(plan["record"]["scene"], "ma52")
            self.assertEqual(plan["steps"][0].argv, ["bash", "run_ma52.sh"])
        self.assertEqual(ml.vision_plan("start", {"scene": "generated"}, self.runs)["record"]["scene"], "generated")
        # Room Search follows the same rule, so its Home button works without MA52.
        with mock.patch.object(ml, "MA52_SCENE", self.runs / "missing.json"):
            plan = ml.search_plan("start", {}, self.runs)
            self.assertEqual(plan["record"]["scene"], "generated")
            self.assertEqual(plan["steps"][0].argv, ["bash", "start_search.sh", "--scene", "generated"])
            self.assertNotIn("MA52 scene", [c.name for c in ml.search_checks("start", {})])
        with mock.patch.object(ml, "MA52_SCENE", marker):
            plan = ml.search_plan("start", {}, self.runs)
            self.assertEqual(plan["record"]["scene"], "ma52")
            self.assertEqual(plan["steps"][0].argv, ["bash", "start_search.sh"])
        self.assertEqual(status["search"]["scene"], status["vision"]["scene"])
        generated = [c["name"] for c in status["search_generated"]["checks"]]
        self.assertIn("Checkpoint `chameleon_best.pt`", generated)
        self.assertEqual(status["search_generated"]["model_scope"]["classes"], {"0": "target"})
        self.assertIn("final mission explores an unknown building", status["combined"]["gap"])
        self.assertEqual(status["combined"]["actions"], ["setup", "mission"])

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

    def test_slow_machine_uses_the_light_lidar(self):
        px4 = self.runs / "PX4-Autopilot"
        (px4 / "Tools" / "simulation" / "gz").mkdir(parents=True)
        def lidar(plan, step):
            argv = next(s.argv for s in plan["steps"] if s.name == step)
            return argv[argv.index("--lidar") + 1] if "--lidar" in argv else "full"
        for detected in (True, False):
            with mock.patch.object(ml, "software_rendering", return_value=detected):
                auto = ml.px4_plan("start", {"px4_dir": str(px4)}, self.runs)
                self.assertEqual(lidar(auto, "px4_world"), "light" if detected else "full")
                self.assertEqual(auto["record"]["lidar"], "light" if detected else "full")
                combined = ml.combined_plan("setup", {"drones": 1, "px4_dir": str(px4), "seed_mode": "explicit", "seed": 3},
                                            self.runs)
                self.assertEqual(lidar(combined, "px4_fleet"), "light" if detected else "full")
                for forced in (True, False):
                    plan = ml.px4_plan("start", {"px4_dir": str(px4), "slow_machine": forced}, self.runs)
                    self.assertEqual(lidar(plan, "px4_world"), "light" if forced else "full")
        with self.assertRaises(ml.LaunchError):
            ml.px4_plan("start", {"px4_dir": str(px4), "slow_machine": "yes"}, self.runs)

    def test_unsupported_inputs_are_refused_before_launch(self):
        manager = ml.LaunchManager(self.runs)
        cases = [("world", "view", {"world_file": "../../etc/passwd"}), ("world", "view", {"world_file": "world-seed1.sdf"}),
                 ("world", "explode", {}), ("nope", "start", {}), ("px4", "start", {"px4_dir": "/definitely/missing/PX4"}),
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

    def test_duplicates_and_shared_resources_are_refused_and_stop_is_graceful(self):
        manager = ml.LaunchManager(self.runs, {"sim_a": fake_demo("Sim A"), "sim_b": fake_demo("Sim B"),
                                               "other": fake_demo("Other domain", resources=("ros-domain:31",))})
        manager.start("sim_a", "start", {})
        wait_for(manager, "sim_a", {"running"})
        with self.assertRaises(RuntimeError) as duplicate:
            manager.start("sim_a", "start", {})
        self.assertIn("already running", str(duplicate.exception))
        with self.assertRaises(RuntimeError) as conflict:
            manager.start("sim_b", "start", {})
        self.assertIn("Sim A is running and also uses ROS 2 domain 0", str(conflict.exception))
        manager.start("other", "start", {})  # No shared resource, so it runs alongside.
        wait_for(manager, "other", {"running"})
        manager.stop("sim_a")
        launch = wait_for(manager, "sim_a", {"stopped"})
        self.assertEqual(launch.exit_codes["main"], 0)
        self.assertIn("graceful stop", manager.log("sim_a", None)["logs"]["main"])
        self.assertEqual(manager._refresh(manager.find("other")).state, "running")  # Stopping one leaves the other.
        manager.start("sim_b", "start", {})  # The domain is free again.
        wait_for(manager, "sim_b", {"running"})
        manager.stop_all()
        wait_for(manager, "sim_b", {"stopped"})
        wait_for(manager, "other", {"stopped"})
        with self.assertRaises(RuntimeError):
            manager.stop("sim_b")

    def test_a_stopping_launch_still_holds_its_resources(self):
        slow = """
import signal, time
signal.signal(signal.SIGINT, lambda *_: None)  # Ignores Ctrl+C, like a launcher waiting for a landing.
print('READY', flush=True)
while True:
    time.sleep(0.05)
"""
        demos = {"slow": fake_demo("Slow", script=slow), "next": fake_demo("Next")}
        demos["slow"]["plan"] = (lambda plan: lambda a, o, r: {**plan(a, o, r), "steps": [ml.Step("main", [sys.executable, "-c", slow], stop_timeout_s=1.5)]})(demos["slow"]["plan"])
        manager = ml.LaunchManager(self.runs, demos)
        manager.start("slow", "start", {})
        wait_for(manager, "slow", {"running"})
        manager.stop("slow")
        wait_for(manager, "slow", {"stopping"})
        with self.assertRaises(RuntimeError) as conflict:
            manager.start("next", "start", {})
        self.assertIn("Slow is stopping", str(conflict.exception))
        launch = wait_for(manager, "slow", {"stopped"}, timeout=20)  # SIGTERM after the 1.5 s Ctrl+C timeout.
        self.assertNotEqual(launch.exit_codes["main"], 0)
        manager.start("next", "start", {})
        wait_for(manager, "next", {"running"})
        manager.stop_all()

    def test_stop_kills_a_child_that_outlives_its_launcher(self):
        # Like `ros2 run drone_flight`: the launcher exits on Ctrl+C, the node it started ignores SIGINT and
        # SIGTERM. Before the fix Mission Control stopped waiting once the launcher exited, leaving the node
        # running; on the lab VM a stale navigator then took the next PX4 launch's waypoint goals.
        child = "import signal, time\nsignal.signal(signal.SIGINT, signal.SIG_IGN)\nsignal.signal(signal.SIGTERM, signal.SIG_IGN)\nwhile True: time.sleep(0.05)\n"
        launcher = (
            "import signal, subprocess, sys, time\n"
            f"child = subprocess.Popen([sys.executable, '-c', {child!r}])\n"
            "print('pid', child.pid, flush=True)\n"
            "signal.signal(signal.SIGINT, lambda *_: sys.exit(0))\n"
            "print('READY', flush=True)\n"
            "while True: time.sleep(0.05)\n")
        demos = {"node": fake_demo("Node", script=launcher)}
        demos["node"]["plan"] = lambda a, o, r: {"steps": [ml.Step("main", [sys.executable, "-c", launcher], stop_timeout_s=1)],
                                                 "resources": {"ros-domain:0"}, "record": {}}
        manager = ml.LaunchManager(self.runs, demos)
        manager.start("node", "start", {})
        wait_for(manager, "node", {"running"})
        deadline = time.monotonic() + 5
        while "pid" not in manager.log("node", None)["logs"]["main"] and time.monotonic() < deadline:
            time.sleep(0.05)
        child_pid = int(manager.log("node", None)["logs"]["main"].split("pid", 1)[1].split()[0])
        manager.stop("node")
        self.assertEqual(wait_for(manager, "node", {"stopping"}, timeout=5).state, "stopping")  # not "stopped" yet
        wait_for(manager, "node", {"stopped"}, timeout=30)  # Ctrl+C 1 s, SIGTERM 10 s, then SIGKILL
        # "stopped" only once the whole group is gone. The killed child is reparented to init, which reaps it.
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline:
            state = subprocess.run(["ps", "-o", "stat=", "-p", str(child_pid)], capture_output=True, text=True).stdout.strip()
            if not state or state.startswith("Z"):
                break
            time.sleep(0.1)
        self.assertTrue(not state or state.startswith("Z"), f"child still running: {state}")

    def test_stop_ends_children_that_left_the_process_group(self):
        # px4_demo/start.py starts the ROS bridge, XRCE agent and static TFs with start_new_session, and Gazebo's
        # server leaves the group too. Stop killed the launcher's group only, so they kept running (ThinkBook).
        child = "import time\nwhile True: time.sleep(0.05)\n"
        launcher = (
            "import signal, subprocess, sys, time\n"
            f"child = subprocess.Popen([sys.executable, '-c', {child!r}], start_new_session=True)\n"
            "print('pid', child.pid, flush=True)\n"
            "signal.signal(signal.SIGINT, lambda *_: sys.exit(0))\n"  # exits without stopping its child
            "print('READY', flush=True)\n"
            "while True: time.sleep(0.05)\n")
        demos = {"node": fake_demo("Node", script=launcher)}
        demos["node"]["plan"] = lambda a, o, r: {"steps": [ml.Step("main", [sys.executable, "-c", launcher], stop_timeout_s=1)],
                                                 "resources": {"ros-domain:0"}, "record": {}}
        manager = ml.LaunchManager(self.runs, demos)
        manager.start("node", "start", {})
        wait_for(manager, "node", {"running"})
        deadline = time.monotonic() + 5
        while "pid" not in manager.log("node", None)["logs"]["main"] and time.monotonic() < deadline:
            time.sleep(0.05)
        child_pid = int(manager.log("node", None)["logs"]["main"].split("pid", 1)[1].split()[0])
        self.assertNotEqual(os.getpgid(child_pid), manager.find("node").processes["main"].pid)  # really escaped
        manager.stop("node")
        wait_for(manager, "node", {"stopped"}, timeout=30)
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline:
            state = subprocess.run(["ps", "-o", "stat=", "-p", str(child_pid)], capture_output=True, text=True).stdout.strip()
            if not state or state.startswith("Z"):
                break
            time.sleep(0.1)
        self.assertTrue(not state or state.startswith("Z"), f"escaped child still running: {state}")

    def test_descendants_follow_parents_across_groups(self):
        table = {10: (1, 100), 11: (10, 101), 12: (11, 102), 13: (1, 103), 14: (12, 104)}
        self.assertEqual(ml.descendants(10, table), {(11, 101), (12, 102), (14, 104)})
        self.assertEqual(ml.descendants(13, table), set())

    def test_combined_mission_deploys_an_evolved_fleet_plan(self):
        import fleet_sim as fs
        px4 = self.runs / "PX4-Autopilot"
        (px4 / "Tools" / "simulation" / "gz").mkdir(parents=True, exist_ok=True)
        plan = fs.fixed_plan([("explorer", fs.RiskProfile(0.6, 0.3, 1.2, 1, 0.15))] * 3)
        (self.runs / "evolution").mkdir(exist_ok=True)
        run_id = "ab" * 16
        record = {"state": "finished", "config": {"hazards": "some"}, "created": 1.0,
                  "best": {"plan": plan.to_dict(), "val": {"score": 700.0}}}
        (self.runs / "evolution" / f"{run_id}.json").write_text(json.dumps(record))
        options = {"px4_dir": str(px4), "seed_mode": "explicit", "seed": 3, "fleet_plan": run_id}
        with mock.patch.object(ml, "software_rendering", return_value=True):
            out = ml.combined_plan("mission", options, self.runs)
        step = next(st for st in out["steps"] if st.name == "room_mission")
        deployment = Path(step.argv[step.argv.index("--deployment") + 1])
        self.assertEqual(json.loads(deployment.read_text())["plan"], plan.to_dict())
        self.assertIs(json.loads(deployment.read_text())["simulated_failures"], False)   # a full map run by default
        with mock.patch.object(ml, "software_rendering", return_value=True):
            dice = ml.combined_plan("mission", {**options, "simulated_failures": True}, self.runs)
        dice_step = next(st for st in dice["steps"] if st.name == "room_mission")
        dice_file = Path(dice_step.argv[dice_step.argv.index("--deployment") + 1])
        self.assertIs(json.loads(dice_file.read_text())["simulated_failures"], True)
        self.assertEqual(out["record"]["fleet_plan"], run_id)
        fleet = next(st for st in out["steps"] if st.name == "px4_fleet")
        self.assertEqual(fleet.argv[fleet.argv.index("--px4-dir") + 1], str(px4.resolve()))   # not the mission folder
        for bad, why in (("not-an-id", "run ID"), ("cd" * 16, "not saved")):
            with self.assertRaises(ml.LaunchError) as error:
                ml.combined_plan("mission", {**options, "fleet_plan": bad}, self.runs)
            self.assertIn(why, str(error.exception))
        with self.assertRaises(ml.LaunchError):     # a 3-drone plan cannot fly one drone
            ml.combined_plan("mission", {**options, "drones": 1}, self.runs)
        with mock.patch.object(ml, "software_rendering", return_value=True):   # no plan: the fixed mission as before
            plain = ml.combined_plan("mission", {k: v for k, v in options.items() if k != "fleet_plan"}, self.runs)
        self.assertNotIn("--deployment", next(st for st in plain["steps"] if st.name == "room_mission").argv)

    def test_combined_mission_adds_the_room_search_runner(self):
        px4 = self.runs / "PX4-Autopilot"
        (px4 / "Tools" / "simulation" / "gz").mkdir(parents=True, exist_ok=True)
        with mock.patch.object(ml, "software_rendering", return_value=True):
            plan = ml.combined_plan("mission", {"drones": 3, "px4_dir": str(px4), "seed_mode": "explicit", "seed": 5,
                                                "rooms": ["bedroom", "kitchen 2", 7]}, self.runs)
            names = [step.name for step in plan["steps"]]
            self.assertEqual(names[-4:], ["rviz", "room_mission", "live_feed", "target_detector"])
            mission = next(s.argv for s in plan["steps"] if s.name == "room_mission")
            self.assertEqual(mission[mission.index("--mode") + 1], "explore")     # the default: an unknown building
            self.assertNotIn("--full-search", mission)
            rooms = ml.combined_plan("mission", {"drones": 3, "px4_dir": str(px4), "seed_mode": "explicit", "seed": 5,
                                                 "mode": "rooms", "rooms": ["bedroom", "kitchen 2", 7]}, self.runs)
            mission = next(s.argv for s in rooms["steps"] if s.name == "room_mission")
            full = ml.combined_plan("mission", {"drones": 3, "px4_dir": str(px4), "full_search": True}, self.runs)
            self.assertIn("--full-search", next(s.argv for s in full["steps"] if s.name == "room_mission"))
            with self.assertRaises(ml.LaunchError):       # no detector: nothing would ever end the mission
                ml.combined_plan("mission", {"drones": 3, "px4_dir": str(px4), "detector": False}, self.runs)
            live = next(s.argv for s in plan["steps"] if s.name == "live_feed")
            self.assertEqual(live[live.index("--out") + 1], plan["record"]["live_dir"])
            self.assertEqual(live[live.index("--mission") + 1], plan["record"]["mission_record"])
            self.assertTrue(next(s.argv for s in plan["steps"] if s.name == "target_detector")[0].endswith(
                ".venv-yolo/bin/python"))
            quiet = ml.combined_plan("mission", {"drones": 3, "px4_dir": str(px4), "detector": False, "full_search": True},
                                     self.runs)
            self.assertNotIn("target_detector", [step.name for step in quiet["steps"]])
            self.assertEqual(mission[:2], ["python3", "room_mission_node.py"])
            self.assertEqual(mission[mission.index("--rooms") + 1], "bedroom,kitchen 2,7")
            self.assertEqual(mission[mission.index("--drones") + 1], "3")
            fleet = next(s.argv for s in plan["steps"] if s.name == "px4_fleet")
            self.assertIn("--no-gui", fleet)                  # headless by default on a slow machine
            self.assertEqual(fleet[fleet.index("--lidar") + 1], "light")
            self.assertEqual(plan["record"]["kind"], "combined-mission")
            self.assertTrue(plan["record"]["mission_record"].endswith("mission.json"))
            setup = ml.combined_plan("setup", {"drones": 1, "px4_dir": str(px4)}, self.runs)
            self.assertNotIn("room_mission", [s.name for s in setup["steps"]])  # setup is unchanged
            names = [c.name for c in ml.combined_checks("mission", {"px4_dir": str(px4)})]
            self.assertIn("Room-search mission node", names)
            self.assertIn("Graphical desktop", names)         # RViz needs the desktop
        for bad in ("bedroom", ["x;rm -rf /"], list(range(13))):
            with self.assertRaises(ml.LaunchError):
                ml.combined_plan("mission", {"px4_dir": str(px4), "rooms": bad}, self.runs)
        with self.assertRaises(ml.LaunchError):
            ml.combined_plan("setup", {"px4_dir": str(px4), "rooms": "all"}, self.runs)  # rooms only for a mission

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
        # Click-a-cell navigation: the start runs grid_navigator, a click publishes one grid goal.
        px4 = self.runs / "PX4-Autopilot"
        (px4 / "Tools" / "simulation" / "gz").mkdir(parents=True, exist_ok=True)
        grid = next(st for st in ml.px4_plan("start", {"px4_dir": str(px4)}, self.runs)["steps"] if st.name == "grid")
        self.assertEqual(grid.argv[:4], ["ros2", "run", "drone_flight", "grid_navigator"])
        self.assertIn(f"snapshot_path:={self.runs / 'px4_grid.json'}", grid.argv)
        click = ml.px4_plan("grid_goal", {"x": 2.3, "y": -1}, self.runs)
        self.assertEqual(click["attach"], "px4")
        self.assertEqual(click["steps"][0].argv[-3:], ["/grid_navigator/goal", "geometry_msgs/msg/PointStamped",
                                                       "{header: {frame_id: map}, point: {x: 2.3, y: -1.0, z: 0.0}}"])
        self.assertEqual(ml.px4_plan("grid_cancel", {}, self.runs)["steps"][0].argv[-3:],
                         ["/grid_navigator/cancel", "std_msgs/msg/Empty", "{}"])
        for bad in ({"x": True, "y": 1}, {"x": 1, "y": "2"}, {"x": 1, "y": 2, "z": 1}, {"x": 500, "y": 0}):
            with self.assertRaises(ml.LaunchError):
                ml.px4_plan("grid_goal", bad, self.runs)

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


class CompatibilityPolicyTests(unittest.TestCase):
    """The real demo plans, with process start-up disabled: nothing launches Gazebo or a UAV."""

    def setUp(self):
        self.temp = TemporaryDirectory()
        self.runs = Path(self.temp.name)
        self.px4 = self.runs / "PX4-Autopilot"
        (self.px4 / "Tools" / "simulation" / "gz").mkdir(parents=True)
        world = self.runs / "world.sdf"
        world.write_text("<sdf/>")
        passing = {name: {**spec, "checks": lambda action, options: [ml.Check("test", True, "ok")]} for name, spec in ml.DEMOS.items()}
        self.patches = [mock.patch.object(ml.LaunchManager, "_run", lambda self, launch: None),
                        mock.patch.object(ml, "_world_file", lambda value, runs: world),
                        mock.patch.dict(os.environ, {"ROS_DOMAIN_ID": "0"})]
        for patch in self.patches:
            patch.start()
        self.demos = passing

    def tearDown(self):
        for patch in reversed(self.patches):
            patch.stop()
        self.temp.cleanup()

    def options(self, demo):
        return {"px4": {"px4_dir": str(self.px4)}, "combined": {"seed_mode": "explicit", "seed": 5}}.get(demo, {})

    def start(self, manager, demo, action, options=None):
        return manager.start(demo, action, self.options(demo) if options is None else options)

    def pair(self, first, second):
        """Start `first`, then try `second`. Returns None if allowed, else the error text."""
        manager = ml.LaunchManager(self.runs, self.demos)
        self.start(manager, *first)
        try:
            self.start(manager, *second)
            return None
        except RuntimeError as error:
            return str(error)

    CASES = [
        (("vision", "start"), True),
        (("search", "start"), True),
        (("slam", "start"), True),
        (("px4", "start"), False),
        (("world", "generate", {"seed_mode": "explicit", "seed": 3}), True),
        (("world", "generate", {"seed_mode": "explicit", "seed": 3, "use_for_simulator": True}), False),
        (("world", "view", {}), True),
        (("world", "dataset", {"plan_only": True}), True),
        (("world", "dataset", {"plan_only": False}), True),
        (("world", "control_panel", {}), False),
    ]

    def test_combined_mission_paired_with_each_demo_in_both_orders(self):
        combined = ("combined", "setup")
        for other, allowed in self.CASES:
            for first, second in ((combined, other), (other, combined)):
                with self.subTest(first=first, second=second):
                    error = self.pair(first, second)
                    if allowed:
                        self.assertIsNone(error)
                    else:
                        self.assertTrue("world.sdf" in error or "UDP port 8888" in error, error)
                        self.assertIn("Stop it first", error)

    def test_combined_sensor_stack_uses_one_domain_and_claims_px4_resources(self):
        manager = ml.LaunchManager(self.runs, self.demos)
        launches = [self.start(manager, "combined", "setup"), self.start(manager, "slam", "start"),
                    self.start(manager, "vision", "start")]
        domains = [manager.find("combined").plan["record"]["fleet"]["ros_domain"],
                   manager.find("slam").plan["record"]["ros_domain"], ml.ros_domains()["px4"]]
        self.assertEqual(domains[0], 0)
        self.assertEqual(len(set(domains + [73])), 4)  # Combined, SLAM, PX4 and MA52 (73) are all different.
        slam_steps = manager.find("slam").plan["steps"]
        self.assertTrue(all(step.env["ROS_DOMAIN_ID"] == "31" and step.env["GZ_PARTITION"] == "mission_control_slam" for step in slam_steps))
        combined = manager.find("combined").plan
        self.assertTrue(all(step.env["ROS_DOMAIN_ID"] == "0" for step in combined["steps"][-5:]))
        self.assertEqual(combined["steps"][ -5].name, "px4_fleet")
        self.assertEqual(combined["steps"][ -4].name, "multi_drone_slam")
        navigation = combined["steps"][-3:]
        self.assertEqual([step.name for step in navigation],
                         ["navigation_1", "navigation_2", "navigation_3"])
        self.assertIn("__ns:=/drone1", navigation[0].argv)
        self.assertIn("base_frame:=drone2/base_link", navigation[1].argv)
        self.assertIn("pose_topic:=/mission_planner/drone2/slam_pose", navigation[1].argv)
        self.assertIn("status_topic:=/px4_2/fmu/out/vehicle_status_v1", navigation[2].argv)
        self.assertIn("peer_pose_topics:=/mission_planner/drone1/slam_pose,/mission_planner/drone3/slam_pose",
                      navigation[1].argv)
        self.assertTrue({"px4-sitl:0", "px4-sitl:1", "px4-sitl:2"}.issubset(combined["resources"]))
        self.assertEqual(len(launches), 3)
        conflict = self.pair(("combined", "setup"), ("px4", "start"))
        self.assertIn("UDP port 8888", conflict)
        px4_manager = ml.LaunchManager(self.runs / "standalone-px4", self.demos)
        self.start(px4_manager, "px4", "start")
        goal = px4_manager.start("px4", "goal", {"x": 1, "y": 1, "z": 1})
        self.assertEqual(px4_manager.find("px4:goal").plan["steps"][0].env["ROS_DOMAIN_ID"], "32")
        self.assertEqual(goal["record"]["ros_domain"], 32)

    def test_rejected_combinations_explain_the_shared_resource(self):
        cases = [
            (("vision", "start"), ("search", "start"), ["ROS 2 domain 73", "Gazebo partition collaborative_uav_assignment", "MA52 simulator"]),
            (("search", "start"), ("vision", "start"), ["ROS 2 domain 73"]),
            (("world", "dataset", {"plan_only": False}), ("world", "control_panel", {}), ["used_seeds.txt"]),
            (("world", "control_panel", {}), ("world", "generate", {"seed_mode": "explicit", "seed": 1, "use_for_simulator": True}), ["world.sdf"]),
        ]
        for first, second, words in cases:
            with self.subTest(first=first, second=second):
                error = self.pair(first, second)
                self.assertIsNotNone(error)
                for word in words:
                    self.assertIn(word, error)

    def test_other_supported_combinations(self):
        for first, second in ((("slam", "start"), ("px4", "start")), (("slam", "start"), ("vision", "start")),
                              (("px4", "start"), ("search", "start")), (("world", "dataset", {"plan_only": False}), ("slam", "start")),
                              (("world", "generate", {"seed_mode": "explicit", "seed": 2}), ("world", "dataset", {"plan_only": True}))):
            with self.subTest(first=first, second=second):
                self.assertIsNone(self.pair(first, second))

    def test_duplicates_and_waypoints_without_px4_are_refused(self):
        manager = ml.LaunchManager(self.runs, self.demos)
        with self.assertRaises(RuntimeError) as early:
            manager.start("px4", "goal", {"x": 1, "y": 1, "z": 1})
        self.assertIn("Start PX4 Navigation", str(early.exception))
        for demo, action in (("combined", "setup"), ("slam", "start"), ("vision", "start"), ("world", "dataset")):
            self.start(manager, demo, action)
            with self.assertRaises(RuntimeError, msg=demo) as again:
                self.start(manager, demo, action)
            self.assertIn("already", str(again.exception))
        px4_manager = ml.LaunchManager(self.runs / "px4", self.demos)
        self.start(px4_manager, "px4", "start")
        px4_manager.start("px4", "goal", {"x": 1, "y": 1, "z": 1})
        with self.assertRaises(RuntimeError) as second_goal:
            px4_manager.start("px4", "goal", {"x": 2, "y": 1, "z": 1})
        self.assertIn("A waypoint goal is already", str(second_goal.exception))

    def test_a_server_domain_shared_with_ma52_is_refused(self):
        with mock.patch.dict(os.environ, {"ROS_DOMAIN_ID": "73"}):
            error = self.pair(("combined", "setup"), ("vision", "start"))
            self.assertIn("ROS 2 domain 73", error)
            self.assertNotIn(73, [ml.ros_domains()[name] for name in ml.DOMAIN_ORDER])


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
        self.assertIn("ros_domains", self.call("/api/demos")[1]["policy"])

    def test_conflicts_return_409_with_the_reason(self):
        self.server.launches.demos = {**ml.DEMOS, "sim_a": fake_demo("Sim A"), "sim_b": fake_demo("Sim B")}
        with mock.patch.dict("mission_server.DEMOS", {"sim_a": {"actions": ["start"]}, "sim_b": {"actions": ["start"]}}):
            self.assertEqual(self.call("/api/demos/sim_a/start", {"action": "start"})[0], 202)
            code, body = self.call("/api/demos/sim_b/start", {"action": "start"})
            self.assertEqual(code, 409)
            self.assertIn("also uses ROS 2 domain 0", body["error"])
            self.assertEqual(self.call("/api/demos/sim_a/stop", {"action": "nope"})[0], 400)
            self.assertEqual(self.call("/api/demos/sim_a/stop", {})[0], 202)
            deadline = time.monotonic() + 10
            while self.server.launches.active(self.server.launches.find("sim_a")) and time.monotonic() < deadline:
                time.sleep(0.05)
            self.assertEqual(self.call("/api/demos/sim_b/start", {"action": "start"})[0], 202)


if __name__ == "__main__":
    unittest.main()
