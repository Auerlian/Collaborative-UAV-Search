"""Launch glue for the Mission Control home buttons.

Each demo reuses the team's own launcher, algorithm and native windows. This file
only checks prerequisites, builds a small set of known commands, starts them in
their own process groups, keeps their logs and stops them with the same Ctrl+C
(SIGINT) the launchers expect from a terminal. Nothing here flies a drone or
decides a mission outcome.
"""
from __future__ import annotations

from dataclasses import asdict, dataclass, field, fields
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import platform
import re
import secrets
import shlex
import shutil
import signal
import subprocess
from threading import Lock, Thread
import time

ROOT = Path(__file__).resolve().parent
PLANNER = ROOT / "mission_planner_handoff"
ROS_SETUP = Path("/opt/ros/jazzy/setup.bash")
WORKSPACE_SETUP = ROOT / "ros2_ws" / "install" / "setup.bash"
SLAM_RVIZ = ROOT / "mission_control_slam.rviz"
MAX_LOG_TAIL = 64 * 1024
MAX_SEED = 2**31 - 1


class LaunchError(ValueError):
    """A request that cannot start: bad option, missing prerequisite or a conflict."""


@dataclass
class Check:
    name: str
    ok: bool
    detail: str
    fix: str = ""


@dataclass
class Step:
    name: str
    argv: list
    ros: bool = False          # Source ROS 2 Jazzy and the workspace before running.
    cwd: Path = ROOT
    delay_s: float = 0.0       # Wait after the previous step started.
    stop_timeout_s: float = 20.0
    finish_first: bool = False  # Wait for this step to exit cleanly before starting the next.
    env: dict = field(default_factory=dict)


# ---------- Prerequisite checks ----------
def tool(name: str, hint: str = "") -> Check:
    found = shutil.which(name)
    return Check(f"`{name}` on PATH", bool(found), found or "not found", hint)


def ros_tool(name: str, hint: str) -> Check:
    """A ROS command is found on PATH or inside the Jazzy install."""
    found = shutil.which(name) or (Path("/opt/ros/jazzy/bin") / name).is_file()
    return Check(f"`{name}`", bool(found), "found" if found else "not found", hint)


def linux() -> Check:
    system = platform.system()
    return Check("Ubuntu 24.04 (Linux)", system == "Linux", system,
                 "This launcher uses ROS 2 Jazzy, Gazebo Harmonic and Linux-only process locks. Run Mission Control on the Ubuntu machine.")


def ros_installed() -> Check:
    return Check("ROS 2 Jazzy", ROS_SETUP.is_file(), str(ROS_SETUP) if ROS_SETUP.is_file() else "missing /opt/ros/jazzy/setup.bash",
                 "sudo apt install ros-jazzy-desktop ros-jazzy-ros-gz")


def display() -> Check:
    if platform.system() != "Linux":
        return Check("Graphical desktop", True, "desktop session")
    ok = bool(os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY"))
    return Check("Graphical desktop", ok, "DISPLAY or WAYLAND_DISPLAY set" if ok else "no DISPLAY",
                 "Start Mission Control from the desktop session so camera, RViz and Gazebo windows can open.")


def path_check(name: str, path: Path, fix: str, directory: bool = False) -> Check:
    ok = path.is_dir() if directory else path.is_file()
    return Check(name, ok, str(path.relative_to(ROOT)) if path.is_relative_to(ROOT) else str(path), "" if ok else fix)


def built(*packages: str) -> Check:
    install = ROOT / "ros2_ws" / "install"
    missing = [p for p in packages if not (install / p).is_dir()]
    build = "cd ros2_ws && colcon build --packages-select " + " ".join(packages)
    return Check("Workspace packages built", not missing, "all built" if not missing else "missing: " + ", ".join(missing),
                 f"source /opt/ros/jazzy/setup.bash && {build}")


def ros_package(name: str, apt: str) -> Check:
    ok = (Path("/opt/ros/jazzy/share") / name).is_dir() or (ROOT / "ros2_ws" / "install" / name).is_dir()
    return Check(f"ROS package `{name}`", ok, "installed" if ok else "not installed", f"sudo apt install {apt}")


def planner_assets() -> list:
    fix_assets = ("Provision MA52 and the checkpoint: python3 handoff/tools/provision.py --scene /path/to/Ma_EnvGen_52People_20261115 "
                  "--weights /path/to/best_optimized.pt (run inside mission_planner_handoff)")
    return [
        path_check("Inference environment `.venv-yolo`", PLANNER / ".venv-yolo" / "bin" / "python",
                   "bash handoff/tools/setup.sh (inside mission_planner_handoff)"),
        path_check("MA52 scene", PLANNER / "Ma_EnvGen_52People_20261115" / "checksums.json", fix_assets),
        path_check("Validated MA52 UAV", PLANNER / "current_others" / "runtime_project" / "drone.sdf", fix_assets),
        path_check("Checkpoint `best_optimized.pt`", PLANNER / "model_weights" / "best_optimized.pt", fix_assets),
    ]


def model_scope() -> dict:
    """The detector classes recorded by the vision handoff, so the page never claims more."""
    evidence = PLANNER / "handoff" / "evidence" / "inference_environment.json"
    try:
        data = json.loads(evidence.read_text())
    except (OSError, ValueError):
        data = {}
    names = data.get("names") or data.get("model", {}).get("names") if isinstance(data, dict) else None
    if not isinstance(names, dict):
        names = _find_names(data) or {"0": "game_figure"}
    return {"classes": {str(k): str(v) for k, v in names.items()}, "source": str(evidence.relative_to(ROOT)),
            "note": "The checkpoint detects the simulated white game_figure. Reliable real-human 3D localisation is not validated."}


def _find_names(data):
    if isinstance(data, dict):
        for key, value in data.items():
            if key == "names" and isinstance(value, dict):
                return value
            found = _find_names(value)
            if found:
                return found
    return None


def planner_sources() -> dict:
    """The diagnostic pose and map sources used by the validated MA52 setup."""
    sources = {"pose_source": "unknown", "map_source": "unknown"}
    try:
        sources["pose_source"] = json.loads((PLANNER / "current_others" / "project_config.json").read_text()).get("pose_source", "unknown")
        sources["ros_domain_id"] = json.loads((PLANNER / "current_others" / "project_config.json").read_text()).get("ros_domain_id")
    except (OSError, ValueError):
        pass
    try:
        match = re.search(r"^map_source:\s*(\S+)", (PLANNER / "mission_planner" / "config.yaml").read_text(), re.M)
        if match:
            sources["map_source"] = match.group(1).strip("'\"")
    except OSError:
        pass
    sources["note"] = ("Diagnostic setup: the map comes from the Gazebo SDF geometry and the pose from Gazebo ground truth, "
                       "not from SLAM.")
    return sources


# ---------- Option validation ----------
def integer(options: dict, name: str, low: int, high: int, default: int) -> int:
    value = options.get(name, default)
    if type(value) is not int or not low <= value <= high:
        raise LaunchError(f"{name} must be a whole number from {low} to {high}")
    return value


def number(options: dict, name: str, low: float, high: float, default: float) -> float:
    value = options.get(name, default)
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not low <= value <= high:
        raise LaunchError(f"{name} must be a number from {low} to {high}")
    return float(value)


def choice(options: dict, name: str, allowed, default):
    value = options.get(name, default)
    if value not in allowed:
        raise LaunchError(f"{name} must be one of {', '.join(map(str, allowed))}")
    return value


def flag(options: dict, name: str, default: bool = False) -> bool:
    value = options.get(name, default)
    if not isinstance(value, bool):
        raise LaunchError(f"{name} must be true or false")
    return value


def only(options: object, allowed: set) -> dict:
    if not isinstance(options, dict):
        raise LaunchError("options must be an object")
    unknown = set(options) - allowed
    if unknown:
        raise LaunchError("Unsupported options: " + ", ".join(sorted(unknown)))
    return options


def resolve_seed(options: dict) -> tuple:
    """Return (seed, how). A random seed is drawn here so it can be saved with the run."""
    mode = choice(options, "seed_mode", ("random", "explicit"), "random")
    if mode == "random":
        return secrets.randbelow(100000), "random"
    return integer(options, "seed", 0, MAX_SEED, 0), "explicit"


# ---------- World generation (Alex) ----------
def world_settings(options: dict):
    import generate_world as gw
    defaults = gw.Settings()
    values = {}
    for f in fields(gw.Settings):
        if f.name not in options:
            continue
        default = getattr(defaults, f.name)
        if f.name == "detail":
            values[f.name] = choice(options, f.name, gw.DETAIL_LEVELS, default)
        elif f.name == "target_difficulty":
            values[f.name] = choice(options, f.name, gw.TARGET_DIFFICULTIES, default)
        elif isinstance(default, int) and not isinstance(default, bool):
            values[f.name] = integer(options, f.name, 0, 50, default)
        else:
            values[f.name] = number(options, f.name, 0.0, 200.0, default)
    return gw.Settings(**values)


WORLD_OPTIONS = {"seed_mode", "seed", "width", "depth", "min_room", "max_room", "split_chance", "corridor_chance", "grid",
                 "cupboard_area", "extra_door_chance", "min_targets", "extra_target_chance", "group_chance", "detail",
                 "target_difficulty", "no_furniture", "colour_rooms", "use_for_simulator"}


def world_preview(options: dict) -> dict:
    """A top-down layout from generate_world.generate, for the page to draw. No files are written."""
    import generate_world as gw
    options = only(options, WORLD_OPTIONS)
    seed, how = resolve_seed(options)
    settings = world_settings(options)
    rooms, types, walls, doors, furniture, targets, spawns, _decor, notes = gw.generate(seed, settings, False)
    return {
        "seed": seed, "seed_mode": how, "settings": asdict(settings),
        "rooms": [{"x": r.x, "y": r.y, "w": r.w, "h": r.h, "type": t} for r, t in zip(rooms, types)],
        "doors": [{"axis": d.axis, "coord": d.coord, "centre": d.centre} for d in doors],
        "furniture": [[{"x": p.x, "y": p.y, "rect": list(p.rect), "name": p.model.name} for p in items] for items in furniture],
        "targets": [{"room": i, "x": p.x, "y": p.y, "hidden": bool(p.on)} for i, p in targets],
        "spawns": [{"room": s.room, "x": s.x, "y": s.y, "yaw": s.yaw} for s in spawns],
        "notes": list(notes),
    }


# ---------- Demo definitions ----------
def world_plan(action: str, options: dict, runs: Path) -> dict:
    import generate_world as gw
    if action == "generate":
        options = only(options, WORLD_OPTIONS)
        seed, how = resolve_seed(options)
        settings = world_settings(options)
        target = ROOT / "world.sdf" if flag(options, "use_for_simulator") else runs / "worlds" / f"world-seed{seed}.sdf"
        target.parent.mkdir(parents=True, exist_ok=True)
        argv = ["python3", "generate_world.py", "--seed", str(seed)]
        for name, value in asdict(settings).items():
            argv += ["--" + name.replace("_", "-"), str(value)]
        if flag(options, "no_furniture"):
            argv.append("--no-furniture")
        if flag(options, "colour_rooms"):
            argv.append("--colour-rooms")
        argv += ["--output", str(target)]
        return {"steps": [Step("generate", argv, finish_first=True)], "simulator": False,
                "record": {"seed": seed, "seed_mode": how, "settings": asdict(settings), "world_file": str(target)}}
    if action == "view":
        options = only(options, {"world_file"})
        world = _world_file(options.get("world_file"), runs)
        return {"steps": [Step("gazebo", ["gz", "sim", str(world)], ros=True)], "simulator": True,
                "record": {"world_file": str(world)}}
    if action == "dataset":
        options = only(options, {"mode", "count", "scan", "plan_only", "assets", "types"})
        mode = choice(options, "mode", ("objects", "rooms"), "objects")
        count = integer(options, "count", 1, 50, 3)
        scan = integer(options, "scan", 1, 3000, 50)
        plan_only = flag(options, "plan_only")
        names = options.get("assets" if mode == "objects" else "types", [])
        if not isinstance(names, list) or len(names) > 10 or not all(isinstance(n, str) and re.fullmatch(r"[A-Za-z0-9_ ]{1,60}", n) for n in names):
            raise LaunchError("Choose up to 10 asset or room names (letters, digits, spaces, underscores)")
        stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
        out = runs / "datasets" / f"{mode}-{stamp}"
        argv = ["python3", "capture_dataset.py", mode, "--count", str(count), "--scan", str(scan), "--output", str(out),
                "--used-seeds", str(ROOT / "used_seeds.txt")]
        if names:
            argv += ["--assets" if mode == "objects" else "--types", *names]
        if plan_only:
            argv.append("--plan-only")
        return {"steps": [Step("capture", argv, ros=not plan_only, stop_timeout_s=30)], "simulator": not plan_only,
                "record": {"mode": mode, "count": count, "plan_only": plan_only, "output": str(out),
                           "used_seeds": str(ROOT / "used_seeds.txt")}}
    if action == "control_panel":
        only(options, set())
        # Tk ignores Ctrl+C until its next event, so Stop escalates after 5 s. Close the window to stop the panel's own jobs.
        return {"steps": [Step("control_panel", ["python3", "control_panel.py"], ros=ROS_SETUP.is_file(), stop_timeout_s=5)], "simulator": False,
                "record": {}}
    raise LaunchError(f"Unknown action {action}")


def _world_file(value, runs: Path) -> Path:
    if value in (None, "", "world.sdf"):
        path = ROOT / "world.sdf"
    elif isinstance(value, str) and re.fullmatch(r"world-seed\d{1,10}\.sdf", value):
        path = runs / "worlds" / value
    else:
        raise LaunchError("world_file must be world.sdf or a generated world-seed<N>.sdf")
    if not path.is_file():
        raise LaunchError(f"{path.name} does not exist yet. Generate a world first.")
    return path


def world_checks(action: str, options: dict) -> list:
    checks = [Check("Python generator", (ROOT / "generate_world.py").is_file(), "generate_world.py")]
    if action == "view":
        checks += [linux(), ros_installed(), ros_tool("gz", "sudo apt install ros-jazzy-ros-gz"), display()]
    if action == "dataset" and not options.get("plan_only"):
        checks += [linux(), ros_installed(), ros_tool("gz", "sudo apt install ros-jazzy-ros-gz"),
                   Check("Plan-only alternative", True, "Tick plan only to check the shot plan without Gazebo")]
    if action == "control_panel":
        try:
            import tkinter  # noqa: F401
            ok = True
        except ImportError:
            ok = False
        checks.append(Check("Tkinter for the native control panel", ok, "available" if ok else "missing", "sudo apt install python3-tk"))
    return checks


def vision_plan(action: str, options: dict, runs: Path) -> dict:
    if action != "start":
        raise LaunchError(f"Unknown action {action}")
    only(options, set())
    return {"steps": [Step("ma52", ["bash", "run_ma52.sh"], cwd=PLANNER, stop_timeout_s=90)], "simulator": True,
            "record": {"model_scope": model_scope(), "outputs": str(PLANNER / "raw_photo")}}


def vision_checks(action: str, options: dict) -> list:
    return [linux(), ros_installed(), ros_tool("gz", "sudo apt install ros-jazzy-ros-gz"), display(), *planner_assets()]


def search_plan(action: str, options: dict, runs: Path) -> dict:
    if action != "start":
        raise LaunchError(f"Unknown action {action}")
    only(options, set())
    return {"steps": [Step("search", ["bash", "start_search.sh"], cwd=PLANNER, stop_timeout_s=90)], "simulator": True,
            "record": {"sources": planner_sources(), "outputs": str(PLANNER / "mission_planner" / "outputs")}}


def search_checks(action: str, options: dict) -> list:
    return [linux(), ros_installed(), ros_tool("gz", "sudo apt install ros-jazzy-ros-gz"),
            ros_tool("rviz2", "sudo apt install ros-jazzy-desktop"), display(), *planner_assets()]


SLAM_PACKAGES = ("drone_measurements", "drone_frontend", "slam_backend", "drone_slam_sim")


def slam_plan(action: str, options: dict, runs: Path) -> dict:
    if action != "start":
        raise LaunchError(f"Unknown action {action}")
    options = only(options, {"loops", "gazebo_gui"})
    loops = integer(options, "loops", 0, 5, 1)
    gui = flag(options, "gazebo_gui", False)
    return {"steps": [
        # Ground-truth TF is off so KISS-ICP and the SLAM backend own map -> drone1/odom -> drone1/base_link.
        Step("simulator", ["ros2", "launch", "drone_slam_sim", "sim.launch.py", "publish_gt_tf:=false", "rviz:=false",
                           f"gui:={'true' if gui else 'false'}", f"loops:={loops}"], ros=True),
        Step("slam", ["ros2", "launch", "slam_backend", "slam_stack.launch.py"], ros=True, delay_s=5),
        Step("rviz", ["rviz2", "-d", str(SLAM_RVIZ), "--ros-args", "-p", "use_sim_time:=true"], ros=True, delay_s=3),
    ], "simulator": True, "record": {"loops": loops, "gazebo_gui": gui, "publish_gt_tf": False}}


def slam_checks(action: str, options: dict) -> list:
    return [linux(), ros_installed(), ros_tool("gz", "sudo apt install ros-jazzy-ros-gz"), display(),
            built(*SLAM_PACKAGES), ros_package("kiss_icp", "ros-jazzy-kiss-icp"),
            ros_package("octomap_server", "ros-jazzy-octomap-server"), path_check("RViz layout", SLAM_RVIZ, "restore mission_control_slam.rviz")]


PX4_PACKAGES = ("drone_measurements", "drone_frontend", "slam_backend", "px4_msgs", "custom_action_interfaces", "drone_flight")
ACTION_TYPE = "custom_action_interfaces/action/TargetSetpointCoordinates"


def px4_dir(options: dict) -> Path:
    value = options.get("px4_dir", "")
    if not isinstance(value, str) or not value or len(value) > 400 or "\0" in value:
        raise LaunchError("Give the path of the PX4-Autopilot checkout")
    return Path(value).expanduser().resolve()


def px4_plan(action: str, options: dict, runs: Path) -> dict:
    if action == "start":
        options = only(options, {"px4_dir", "gazebo_gui"})
        folder = px4_dir(options)
        if not (folder / "Tools" / "simulation" / "gz").is_dir():
            raise LaunchError(f"PX4 Gazebo sources are missing from {folder}")
        gui = flag(options, "gazebo_gui", True)
        return {"steps": [
            Step("dds_agent", ["MicroXRCEAgent", "udp4", "-p", "8888"]),
            Step("px4_world", ["python3", "px4_demo/start.py", "--px4-dir", str(folder)] + ([] if gui else ["--no-gui"]),
                 ros=True, delay_s=1, stop_timeout_s=30),
            Step("slam", ["ros2", "launch", "slam_backend", "slam_stack.launch.py", "rviz:=false"], ros=True, delay_s=15),
            Step("rviz", ["rviz2", "-d", str(SLAM_RVIZ), "--ros-args", "-p", "use_sim_time:=true"], ros=True, delay_s=2),
            Step("navigator", ["ros2", "run", "drone_flight", "drone_flight"], ros=True, delay_s=5),
        ], "simulator": True, "record": {"px4_dir": str(folder), "gazebo_gui": gui}}
    if action == "goal":
        options = only(options, {"x", "y", "z"})
        goal = {k: number(options, k, -100.0, 100.0, 0.0) for k in ("x", "y")}
        goal["z"] = number(options, "z", 0.2, 5.0, 1.0)
        text = "{x: %s, y: %s, z: %s}" % (goal["x"], goal["y"], goal["z"])
        return {"steps": [Step("goal", ["ros2", "action", "send_goal", "/target_setpoint_coordinates", ACTION_TYPE, text, "--feedback"],
                               ros=True, stop_timeout_s=10)], "simulator": False, "attach": "px4", "record": {"goal": goal}}
    raise LaunchError(f"Unknown action {action}")


def px4_checks(action: str, options: dict) -> list:
    checks = [linux(), ros_installed(), ros_tool("gz", "sudo apt install ros-jazzy-ros-gz"), built(*PX4_PACKAGES)]
    if action == "start":
        checks += [tool("MicroXRCEAgent", "Build the vendored ros2_ws/src/Micro-XRCE-DDS-Agent with CMake and install it"),
                   ros_package("octomap_server", "ros-jazzy-octomap-server"), display()]
        try:
            folder = px4_dir(options)
            checks.append(Check("PX4-Autopilot checkout", (folder / "Tools" / "simulation" / "gz").is_dir(), str(folder),
                                "Clone PX4-Autopilot at the revision matching ros2_ws/src/px4_msgs and give its path"))
        except LaunchError as error:
            checks.append(Check("PX4-Autopilot checkout", False, str(error), "Enter the checkout path"))
    return checks


def combined_plan(action: str, options: dict, runs: Path) -> dict:
    if action != "setup":
        raise LaunchError(f"Unknown action {action}")
    options = only(options, WORLD_OPTIONS | {"drones", "gazebo_gui"})
    drones = choice(options, "drones", (1, 3), 3)
    gui = flag(options, "gazebo_gui", True)
    world = world_plan("generate", {**{k: v for k, v in options.items() if k not in ("drones", "gazebo_gui")},
                                    "use_for_simulator": True}, runs)
    setup_id = secrets.token_hex(8)
    record = {"setup_id": setup_id, "kind": "combined-setup", "created": datetime.now(timezone.utc).isoformat(),
              "world": world["record"], "fleet": {"drones": drones, "launcher": "start.py", "gazebo_gui": gui},
              "mission_runner": None, "missing": COMBINED_GAP}
    return {"steps": world["steps"] + [Step("root_simulator", ["python3", "start.py", "--drones", str(drones)]
                                            + ([] if gui else ["--no-gui"]), ros=True, delay_s=1, stop_timeout_s=20)],
            "simulator": True, "record": record, "save_setup": True}


def combined_checks(action: str, options: dict) -> list:
    return [linux(), ros_installed(), ros_tool("gz", "sudo apt install ros-jazzy-ros-gz"), display()]


COMBINED_GAP = ("No verified combined mission runner exists. Nothing yet runs the team's task, role, collaboration and risk "
                "modules against the Gazebo drones and writes a mission record that Mission Control can open by run ID. "
                "The planner (MA52) is single-UAV with ground-truth pose, and the PX4 navigator flies one drone.")


DEMOS = {
    "world": {"title": "World & Dataset", "owner": "Alex", "plan": world_plan, "checks": world_checks,
              "actions": ["generate", "view", "dataset", "control_panel"],
              "entry": "generate_world.py, capture_dataset.py, control_panel.py"},
    "vision": {"title": "Vision", "owner": "Ma", "plan": vision_plan, "checks": vision_checks, "actions": ["start"],
               "ready": r"supervisor are ready", "entry": "mission_planner_handoff/run_ma52.sh"},
    "search": {"title": "Room Search", "owner": "Fan", "plan": search_plan, "checks": search_checks, "actions": ["start"],
               "ready": r"MANUAL READY", "entry": "mission_planner_handoff/start_search.sh"},
    "slam": {"title": "SLAM", "owner": "Ahmad", "plan": slam_plan, "checks": slam_checks, "actions": ["start"],
             "entry": "ros2 launch drone_slam_sim sim.launch.py + ros2 launch slam_backend slam_stack.launch.py"},
    "px4": {"title": "PX4 Navigation", "owner": "Abdal", "plan": px4_plan, "checks": px4_checks, "actions": ["start", "goal"],
            "ready": r"Started 1 drone", "entry": "px4_demo/start.py + drone_flight"},
    "combined": {"title": "Combined Mission", "owner": "Team", "plan": combined_plan, "checks": combined_checks,
                 "actions": ["setup"], "entry": "start.py (fleet) + Mission Control viewer"},
}


# ---------- Results read from the demos' own outputs ----------
def search_result(started: float) -> dict:
    """Latest MA52 search folder written after this launch: lifecycle stages and the last planner state."""
    root = PLANNER / "mission_planner" / "outputs"
    folders = sorted((p for p in root.glob("search_*") if p.is_dir() and p.stat().st_mtime >= started - 5),
                     key=lambda p: p.stat().st_mtime) if root.is_dir() else []
    if not folders:
        return {"output": None}
    folder = folders[-1]
    result = {"output": str(folder.relative_to(ROOT))}
    stages = _jsonl(folder / "lifecycle.jsonl")
    result["stages"] = [s.get("stage") for s in stages][-8:]
    states = _jsonl(folder / "status_events.jsonl")
    if states:
        last = states[-1]
        result.update(state=last.get("state"), coverage=last.get("coverage"), region=last.get("region_id"),
                      reason=last.get("reason"), map_source=last.get("map_source"), frame=last.get("frame_id"))
    return result


def px4_goal_result(log: str) -> dict:
    """Feedback and the action result printed by `ros2 action send_goal --feedback`."""
    feedback = re.findall(r"current_x:\s*(-?[\d.eE+-]+)\s*\n\s*current_y:\s*(-?[\d.eE+-]+)\s*\n\s*current_z:\s*(-?[\d.eE+-]+)", log)
    result = re.findall(r"result:\s*['\"]?([^'\"\n]+)", log)
    status = re.findall(r"Goal finished with status:\s*(\w+)", log)
    outcome = None
    if result:
        text = result[-1]
        outcome = "reached" if "reached" in text else "blocked" if "blocked" in text else text
    return {"feedback": [list(map(float, f)) for f in feedback[-20:]], "result": result[-1] if result else None,
            "status": status[-1] if status else None, "outcome": outcome,
            "accepted": "Goal accepted" in log, "rejected": "Goal was rejected" in log}


def _jsonl(path: Path) -> list:
    items = []
    try:
        for line in path.read_text(errors="replace").splitlines()[-2000:]:
            try:
                items.append(json.loads(line))
            except ValueError:
                continue
    except OSError:
        pass
    return items


def dataset_result(output: str) -> dict:
    path = Path(output)
    if not path.is_dir():
        return {"output": output, "images": 0}
    images = [p for p in path.rglob("*") if p.suffix.lower() in (".png", ".jpg", ".jpeg")]
    return {"output": output, "images": len(images), "examples": [str(p.relative_to(path)) for p in images[:5]]}


# ---------- Process management ----------
class Launch:
    """One demo launch: its processes, logs and state."""
    def __init__(self, demo: str, action: str, plan: dict, folder: Path):
        self.id = f"{demo}-{action}-{datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S')}-{secrets.token_hex(2)}"
        self.demo, self.action, self.plan, self.folder = demo, action, plan, folder / self.id
        self.folder.mkdir(parents=True, exist_ok=True)
        self.started = time.time()
        self.state = "starting"
        self.detail = ""
        self.processes = {}
        self.exit_codes = {}
        self.stop_requested = False
        self.lock = Lock()

    def log_path(self, step: str) -> Path:
        return self.folder / f"{step}.log"

    def summary(self) -> dict:
        return {"id": self.id, "demo": self.demo, "action": self.action, "state": self.state, "detail": self.detail,
                "started": datetime.fromtimestamp(self.started, timezone.utc).isoformat(), "record": self.plan.get("record", {}),
                "steps": [{"name": s.name, "command": shell_text(s), "running": s.name in self.processes and self.processes[s.name].poll() is None,
                           "exit_code": self.exit_codes.get(s.name)} for s in self.plan["steps"]],
                "logs": str(self.folder.relative_to(ROOT)) if self.folder.is_relative_to(ROOT) else str(self.folder),
                "stop_requested": self.stop_requested}


def shell_text(step: Step) -> str:
    text = " ".join(shlex.quote(str(a)) for a in step.argv)
    return f"(cd {shlex.quote(str(step.cwd))} && {text})" if step.cwd != ROOT else text


def command_for(step: Step) -> list:
    """Run ROS steps through bash so ROS 2 Jazzy and the workspace overlay are sourced, like a terminal."""
    if not step.ros:
        return [str(a) for a in step.argv]
    sources = [f"source {shlex.quote(str(ROS_SETUP))}"]
    if WORKSPACE_SETUP.is_file():
        sources.append(f"source {shlex.quote(str(WORKSPACE_SETUP))}")
    return ["bash", "-c", " && ".join(sources + ["exec " + " ".join(shlex.quote(str(a)) for a in step.argv)])]


class LaunchManager:
    """Start, watch and stop the demos. One simulator demo runs at a time."""
    def __init__(self, runs: Path, demos: dict | None = None):
        self.runs = runs
        self.folder = runs / "launches"
        self.demos = demos if demos is not None else DEMOS
        self.lock = Lock()
        self.launches = {}  # demo -> latest Launch

    def checks(self, demo: str, action: str, options: dict) -> list:
        spec = self._spec(demo, action)
        return spec["checks"](action, options if isinstance(options, dict) else {})

    def status(self) -> dict:
        with self.lock:
            out = {}
            for name, spec in self.demos.items():
                launch = self.launches.get(name)
                checks = [asdict(c) for c in spec["checks"](spec["actions"][0], {})]
                out[name] = {"title": spec["title"], "owner": spec["owner"], "actions": spec["actions"], "entry": spec.get("entry"),
                             "checks": checks, "ready": all(c["ok"] for c in checks),
                             "launch": self._refresh(launch).summary() if launch else None}
            out["vision"]["model_scope"] = model_scope()
            out["search"]["sources"] = planner_sources()
            out["combined"]["gap"] = COMBINED_GAP
            goal = self.launches.get("px4:goal")
            out["px4"]["goal"] = self._refresh(goal).summary() if goal else None
            return out

    def _spec(self, demo: str, action: str) -> dict:
        spec = self.demos.get(demo)
        if spec is None:
            raise LaunchError(f"Unknown demo {demo!r}")
        if action not in spec["actions"]:
            raise LaunchError(f"{spec['title']} has no action {action!r}")
        return spec

    def start(self, demo: str, action: str, options: object) -> dict:
        spec = self._spec(demo, action)
        options = options if isinstance(options, dict) else {}
        plan = spec["plan"](action, options, self.runs)
        failed = [c for c in spec["checks"](action, options) if not c.ok]
        if failed:
            raise LaunchError("Missing prerequisites: " + "; ".join(f"{c.name} ({c.detail})" for c in failed))
        with self.lock:
            attach = plan.get("attach")
            if attach:
                parent = self._refresh(self.launches.get(attach))
                if not parent or parent.state not in ("running", "starting"):
                    raise RuntimeError("Start the PX4 navigation demo before sending a waypoint")
                goal = self.launches.get(f"{attach}:goal")
                if goal and self._refresh(goal).state in ("starting", "running"):
                    raise RuntimeError("A waypoint goal is already active. Wait for its result or cancel it.")
            current = self._refresh(self.launches.get(demo))
            if not attach and current and current.state in ("starting", "running", "stopping"):
                raise RuntimeError(f"{spec['title']} is already {current.state}. Stop it first.")
            if plan["simulator"]:
                for other, launch in self.launches.items():
                    launch = self._refresh(launch)
                    if other != demo and launch and launch.plan["simulator"] and launch.state in ("starting", "running", "stopping"):
                        raise RuntimeError(f"{self.demos[other.split(':')[0]]['title']} is using Gazebo/ROS. Stop it before starting another simulator demo.")
            launch = Launch(demo, action, plan, self.folder)
            self.launches[f"{attach}:goal" if attach else demo] = launch
        if plan.get("save_setup"):
            setups = self.runs / "combined"
            setups.mkdir(parents=True, exist_ok=True)
            (setups / f"{plan['record']['setup_id']}.json").write_text(json.dumps(plan["record"], indent=2) + "\n")
        (launch.folder / "launch.json").write_text(json.dumps(launch.summary(), indent=2, default=str) + "\n")
        Thread(target=self._run, args=(launch,), daemon=True).start()
        return launch.summary()

    def _run(self, launch: Launch) -> None:
        for index, step in enumerate(launch.plan["steps"]):
            deadline = time.monotonic() + step.delay_s
            while time.monotonic() < deadline:
                if launch.stop_requested or self._any_failed(launch):
                    break
                time.sleep(0.1)
            if launch.stop_requested or self._any_failed(launch):
                break
            previous = launch.plan["steps"][index - 1] if index else None
            if previous and previous.finish_first:
                process = launch.processes.get(previous.name)
                if process is None or process.wait() != 0:
                    break
            try:
                log = launch.log_path(step.name).open("ab")
                env = dict(os.environ, PYTHONUNBUFFERED="1", **step.env)
                process = subprocess.Popen(command_for(step), cwd=step.cwd, stdout=log, stderr=subprocess.STDOUT,
                                           stdin=subprocess.DEVNULL, env=env, start_new_session=True)
                log.close()
            except OSError as error:
                with launch.lock:
                    launch.state, launch.detail = "failed", f"{step.name} could not start: {error}"
                self.stop_launch(launch)
                return
            with launch.lock:
                launch.processes[step.name] = process
        with launch.lock:
            if launch.state == "starting" and not launch.stop_requested and not self._any_failed(launch):
                ready = self.demos[launch.demo].get("ready")
                launch.state = "starting" if ready else "running"

    def _any_failed(self, launch: Launch) -> bool:
        return any(p.poll() not in (None, 0) for p in launch.processes.values())

    def _refresh(self, launch: Launch | None) -> Launch | None:
        """Update state from the processes and logs."""
        if launch is None:
            return None
        with launch.lock:
            for name, process in launch.processes.items():
                code = process.poll()
                if code is not None:
                    launch.exit_codes[name] = code
            if launch.state in ("finished", "failed", "stopped"):
                return launch
            started_all = len(launch.processes) == len(launch.plan["steps"])
            alive = [p for p in launch.processes.values() if p.poll() is None]
            ready = self.demos[launch.demo].get("ready")
            if launch.state == "starting" and ready and started_all and self._log_has(launch, ready):
                launch.state = "running"
            if launch.processes and not alive and (started_all or self._any_failed(launch)):
                codes = launch.exit_codes
                if launch.stop_requested:
                    launch.state, launch.detail = "stopped", "stopped from Mission Control"
                elif any(codes.values()):
                    bad = [f"{n} exited with {c}" for n, c in codes.items() if c]
                    launch.state, launch.detail = "failed", "; ".join(bad) + f". See {launch.folder.name}/"
                else:
                    launch.state, launch.detail = "finished", "all processes exited normally"
            elif self._any_failed(launch) and not launch.stop_requested and launch.state != "stopping":
                bad = [f"{n} exited with {c}" for n, c in launch.exit_codes.items() if c]
                launch.state, launch.detail = "failed", "; ".join(bad)
                Thread(target=self.stop_launch, args=(launch,), daemon=True).start()
        return launch

    def _log_has(self, launch: Launch, pattern: str) -> bool:
        for step in launch.plan["steps"]:
            try:
                with launch.log_path(step.name).open("rb") as f:
                    if re.search(pattern, f.read().decode(errors="replace")):
                        return True
            except OSError:
                continue
        return False

    def stop(self, demo: str) -> dict:
        with self.lock:
            launch = self._refresh(self.launches.get(demo))
        if launch is None or launch.state not in ("starting", "running", "failed"):
            raise RuntimeError("Nothing from this demo is running")
        Thread(target=self.stop_launch, args=(launch,), daemon=True).start()
        return launch.summary()

    def stop_launch(self, launch: Launch) -> None:
        """Ctrl+C each process group, newest first, then escalate only after the launcher's own timeout."""
        with launch.lock:
            launch.stop_requested = True
            if launch.state in ("starting", "running"):
                launch.state = "stopping"
        for step in reversed(launch.plan["steps"]):
            process = launch.processes.get(step.name)
            if process is None or process.poll() is not None:
                continue
            for sig, wait in ((signal.SIGINT, step.stop_timeout_s), (signal.SIGTERM, 10), (signal.SIGKILL, 5)):
                try:
                    os.killpg(process.pid, sig)
                except (ProcessLookupError, PermissionError):
                    break
                try:
                    process.wait(timeout=wait)
                    break
                except subprocess.TimeoutExpired:
                    continue
        with launch.lock:
            launch.exit_codes.update({n: p.poll() for n, p in launch.processes.items()})
            if launch.state == "stopping":
                launch.state, launch.detail = "stopped", "stopped from Mission Control"

    def stop_all(self) -> None:
        for launch in list(self.launches.values()):
            if self._refresh(launch).state in ("starting", "running"):
                self.stop_launch(launch)

    def log(self, demo: str, step: str | None) -> dict:
        with self.lock:
            launch = self._refresh(self.launches.get(demo))
        if launch is None:
            raise LaunchError("This demo has not been launched in this session")
        names = [s.name for s in launch.plan["steps"]]
        if step is not None and step not in names:
            raise LaunchError("Unknown log")
        text = {}
        for name in ([step] if step else names):
            try:
                with launch.log_path(name).open("rb") as f:
                    f.seek(0, os.SEEK_END)
                    size = f.tell()
                    f.seek(max(0, size - MAX_LOG_TAIL))
                    text[name] = f.read().decode(errors="replace")
            except OSError:
                text[name] = ""
        return {"launch": launch.summary(), "logs": text, "result": self.result(launch, text)}

    def result(self, launch: Launch, text: dict) -> dict:
        record = launch.plan.get("record", {})
        if launch.demo == "search":
            return search_result(launch.started)
        if launch.demo == "px4" and launch.action == "goal":
            return px4_goal_result(text.get("goal", ""))
        if launch.demo == "world" and launch.action == "dataset":
            return dataset_result(record.get("output", ""))
        if launch.demo in ("world", "combined") and "generate" in text:
            summary = re.search(r"Wrote (.+?) with (\d+) rooms, (\d+) doors and (\d+) walls \(seed (\d+)\)", text["generate"])
            if summary:
                return {"world_file": summary.group(1), "rooms": int(summary.group(2)), "doors": int(summary.group(3)),
                        "seed": int(summary.group(5))}
        return {}

    def goal_log(self) -> dict | None:
        launch = self.launches.get("px4:goal")
        if not launch:
            return None
        return self.log("px4:goal", None)
