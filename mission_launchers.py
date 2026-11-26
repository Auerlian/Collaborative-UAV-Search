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
import xml.etree.ElementTree as ET

import furniture_catalogue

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


CHAMELEON_REPORT = PLANNER / "model_weights" / "chameleon_best.json"


def chameleon_scope() -> dict:
    """The generated-world detector's classes and validation metrics, from the training report beside it."""
    try:
        report = json.loads(CHAMELEON_REPORT.read_text())
    except (OSError, ValueError):
        report = {}
    checkpoint = report.get("checkpoint", {}) if isinstance(report, dict) else {}
    classes = checkpoint.get("classes") if isinstance(checkpoint.get("classes"), dict) else {"0": "target"}
    test = (report.get("metrics") or {}).get("test") if isinstance(report, dict) else None
    note = ("Fine-tuned on the chameleon target in generated worlds." +
            (f" Test mAP50 {test['mAP50']:.2f}, recall {test['recall']:.2f}." if isinstance(test, dict) and "mAP50" in test
             else " Not trained yet, or no training report: run train_target_detector.py."))
    return {"classes": {str(k): str(v) for k, v in classes.items()}, "source": str(CHAMELEON_REPORT.relative_to(ROOT)),
            "note": note}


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


def resolve_generated_world_seed(options: dict, settings, generator) -> tuple:
    """Choose a world seed whose generated layout can hold the PX4 start fleet.

    Alex's generator rejects layouts without room for all three spawn poses.
    Random Mission Control requests should retry those seeds instead of failing
    after the user has already started the Combined Mission workflow. Explicit
    seeds keep their exact reproducible behavior and surface the generator's
    validation error unchanged.
    """
    seed, how = resolve_seed(options)
    for attempt in range(100):
        try:
            generator.generate(seed, settings, False)
            return seed, how
        except ValueError:
            if how != "random":
                raise
            if attempt == 99:
                raise LaunchError("Could not find a random world seed that fits all three drone spawns")
            seed = secrets.randbelow(MAX_SEED + 1)


# ---------- Shared resources and isolation ----------
# Two launches may run together only if their resource sets do not overlap. A resource
# is something that cannot be shared safely: a ROS 2 domain (topics such as /clock,
# /drone_0/* and /drone1/points and TF frames would mix), a Gazebo partition, a fixed
# port, a lock or a file that one launch writes and another reads.
RESOURCE_TEXT = {
    "ros-domain": "ROS 2 domain {} (their /clock, drone topics, TF frames and node names would mix)",
    "gz-partition": "Gazebo partition {} (both worlds would publish on the same Gazebo transport)",
    "file": "the file {} (one launch writes it while the other depends on it)",
    "udp-port": "UDP port {} (the PX4 Micro XRCE-DDS agent)",
    "px4-sitl": "PX4 SITL instance {} (fixed MAVLink and simulator ports)",
    "lock": "the {} lock (the launcher itself refuses a second copy)",
}
DOMAIN_ORDER = ("slam", "px4", "dataset", "control_panel", "world_view")


def describe_resource(resource: str) -> str:
    kind, _, value = resource.partition(":")
    return RESOURCE_TEXT.get(kind, "{}").format(value or resource)


def ros_domains() -> dict:
    """The ROS 2 domain of every launch Mission Control can start.

    Combined Mission keeps the server's own domain (ROS_DOMAIN_ID, default 0), so the
    team's default graph is the combined fleet. MA52 forces the domain in its
    project_config.json. Every other ROS demo gets its own domain, so its topics and TF
    frames never reach the combined fleet or each other.
    """
    try:
        base = int(os.environ.get("ROS_DOMAIN_ID", "0"))
    except ValueError:
        base = 0
    planner = planner_sources().get("ros_domain_id")
    planner = planner if isinstance(planner, int) else 73
    taken = {base, planner}
    spare = iter(d for d in range(31, 100) if d not in taken)
    domains = {"combined": base, "planner": planner}
    for name in DOMAIN_ORDER:
        domains[name] = next(spare)
    return domains


def isolated(domain: int, partition: str | None) -> dict:
    env = {"ROS_DOMAIN_ID": str(domain)}
    if partition:
        env["GZ_PARTITION"] = partition
    return env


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
    settings = world_settings(options)
    seed, how = resolve_generated_world_seed(options, settings, gw)
    rooms, types, walls, doors, furniture, targets, spawns, _decor, notes = gw.generate(seed, settings, False)
    if flag(options, "no_furniture"):
        furniture = [[] for _ in rooms]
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
        settings = world_settings(options)
        seed, how = resolve_generated_world_seed(options, settings, gw)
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
        return {"steps": [Step("generate", argv, finish_first=True)], "resources": {f"file:{target.relative_to(ROOT) if target.is_relative_to(ROOT) else target}"},
                "record": {"seed": seed, "seed_mode": how, "settings": asdict(settings), "world_file": str(target)}}
    if action == "view":
        options = only(options, {"world_file"})
        world = _world_file(options.get("world_file"), runs)
        domain = ros_domains()["world_view"]
        # Its own Gazebo partition, so this viewer never joins another demo's world.
        return {"steps": [Step("gazebo", ["gz", "sim", str(world)], ros=True, env=isolated(domain, "mission_control_world_view"))],
                "resources": {"gz-partition:mission_control_world_view"},
                "record": {"world_file": str(world), "ros_domain": domain, "gz_partition": "mission_control_world_view"}}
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
        domain = ros_domains()["dataset"]
        # capture_dataset.py sets its own Gazebo partition; its camera bridge gets a private ROS domain.
        return {"steps": [Step("capture", argv, ros=not plan_only, stop_timeout_s=30, env={} if plan_only else isolated(domain, None))],
                "resources": set() if plan_only else {"file:used_seeds.txt", f"ros-domain:{domain}"},
                "record": {"mode": mode, "count": count, "plan_only": plan_only, "output": str(out),
                           "used_seeds": str(ROOT / "used_seeds.txt"), "ros_domain": None if plan_only else domain}}
    if action == "control_panel":
        only(options, set())
        # Tk ignores Ctrl+C until its next event, so Stop escalates after 5 s. Close the window to stop the panel's own jobs.
        domain = ros_domains()["control_panel"]
        # The panel can write world.sdf, record capture seeds and run start.py, so it holds those files.
        return {"steps": [Step("control_panel", ["python3", "control_panel.py"], ros=ROS_SETUP.is_file(), stop_timeout_s=5,
                               env=isolated(domain, None))],
                "resources": {"file:world.sdf", "file:used_seeds.txt", f"ros-domain:{domain}"}, "record": {"ros_domain": domain}}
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


def world_layout(filename: str, runs: Path) -> dict:
    """Geometry from a saved generated Gazebo world, without starting the simulator."""
    path = _world_file(filename, runs)
    if path.resolve().parent != path.parent.resolve() or path.stat().st_size > 16 * 1024 * 1024:
        raise LaunchError("The world file is outside the viewer directory or too large")
    try:
        world = ET.parse(path).getroot().find("world")
    except ET.ParseError as error:
        raise LaunchError("The saved Gazebo world is incomplete or invalid") from error
    if world is None:
        raise LaunchError("The SDF file contains no Gazebo world")

    def position(node):
        return [float(value) for value in (node.findtext("pose") or "0 0 0 0 0 0").split()]

    def boxes(nodes):
        for node in nodes:
            size = node.findtext("geometry/box/size")
            if size:
                x, y, z, *_ = position(node)
                width, depth, height = map(float, size.split())
                yield x, y, z, width, depth, height

    models = world.findall("model")
    floor = next((model for model in models if model.get("name") == "floor"), None)
    footprint = next(boxes(floor.findall("link/collision")), None) if floor is not None else None
    if footprint is None:
        raise LaunchError("The saved world has no generated floor footprint")
    cx, cy, _, width, depth, _ = footprint
    rooms, walls, targets, spawns = [], [], [], []
    for model in models:
        name = model.get("name", "")
        room = re.fullmatch(r"room_(\d+)_floor", name)
        if room:
            rect = next(boxes(model.findall("link/visual")), None)
            if rect:
                x, y, _, w, h, _ = rect
                rooms.append({"x": x - w / 2, "y": y - h / 2, "w": w, "h": h, "type": f"Room {int(room[1]) + 1}"})
        elif name.startswith("wall_"):
            for x, y, z, w, h, height in boxes(model.findall("link/collision")):
                if z - height / 2 < .25:  # exclude lintels, so door gaps remain open
                    walls.append([x - w / 2, y - h / 2, x + w / 2, y + h / 2])
        elif name.startswith("target_"):
            x, y, *_ = position(model)
            targets.append({"x": x, "y": y})
    for frame in world.findall("frame"):
        if frame.get("name", "").startswith("drone_spawn_"):
            x, y, *_ = position(frame)
            spawns.append({"x": x, "y": y})
    fuel_models = {item.uri: item for item in vars(furniture_catalogue).values()
                   if isinstance(item, furniture_catalogue.Model) and item.path is None}
    geometry = []
    for model in models:
        name = model.get("name", "")
        if name == "ceiling":  # same cutaway as looking down through Gazebo's ceiling
            continue
        visual_boxes = [node for node in model.findall("link/visual")
                        if node.find("geometry/box/size") is not None]
        kind = ("floor" if name == "floor" or re.fullmatch(r"room_\d+_floor", name)
                else "wall" if name.startswith("wall_")
                else "target" if name.startswith("target_") else "prop")
        nodes = visual_boxes or model.findall("link/collision")
        for node in nodes:
            size = node.findtext("geometry/box/size")
            if size is None:
                continue
            colour = node.findtext("material/diffuse")
            geometry.append({"pose": position(model), "local": position(node),
                             "size": list(map(float, size.split())), "kind": kind,
                             "colour": list(map(float, colour.split()[:3])) if colour else None})
    for node in world.findall("include"):
        asset = fuel_models.get(node.findtext("uri"))
        if asset:
            geometry.append({"pose": position(node),
                             "local": [*asset.centre, asset.base + asset.size[2] / 2, 0, 0, 0],
                             "size": asset.size, "kind": "prop", "colour": None})

    files = ["world.sdf"] if (ROOT / "world.sdf").is_file() else []
    files.extend(sorted(p.name for p in (runs / "worlds").glob("world-seed*.sdf")
                        if re.fullmatch(r"world-seed\d{1,10}\.sdf", p.name)))
    return {"file": path.name, "files": files, "bounds": [cx - width / 2, cy - depth / 2, cx + width / 2, cy + depth / 2],
            "rooms": rooms, "walls": walls, "targets": targets, "spawns": spawns, "geometry": geometry}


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


def ma52_resources() -> set:
    """run_ma52.sh and start_search.sh force the domain and partition in project_config.json and share its locks."""
    try:
        config = json.loads((PLANNER / "current_others" / "project_config.json").read_text())
    except (OSError, ValueError):
        config = {}
    domain = config.get("ros_domain_id", 73)
    return {f"ros-domain:{domain}", f"gz-partition:{config.get('gz_partition', 'collaborative_uav_assignment')}",
            "lock:MA52 simulator (current_others/logs/simulate.lock)"}


MA52_SCENE = PLANNER / "Ma_EnvGen_52People_20261115" / "checksums.json"


def vision_scene(options: dict) -> str:
    """`auto` flies MA52 when its scene is provisioned, otherwise the generated world with the chameleon detector."""
    scene = choice(options, "scene", ("auto", "ma52", "generated"), "auto")
    if scene == "auto":
        return "ma52" if MA52_SCENE.is_file() else "generated"
    return scene


def vision_plan(action: str, options: dict, runs: Path) -> dict:
    if action != "start":
        raise LaunchError(f"Unknown action {action}")
    scene = vision_scene(only(options, {"scene"}))
    if scene == "ma52":
        step = Step("ma52", ["bash", "run_ma52.sh"], cwd=PLANNER, stop_timeout_s=90)
        scope = model_scope()
    else:
        # Manual flight with live detection in runtime_project/world.sdf (what start_search.sh --scene generated
        # flies, without the planner): Gazebo, keyboard and the camera window with the chameleon checkpoint.
        step = Step("generated", ["python3", "main.py", "run", "--scene", "generated", "--drones", "1", "--detect",
                                  "--weights", "model_weights/chameleon_best.pt"], cwd=PLANNER, ros=True, stop_timeout_s=90)
        scope = chameleon_scope()
    return {"steps": [step], "resources": ma52_resources(),
            "record": {"scene": scene, "model_scope": scope, "outputs": str(PLANNER / "raw_photo")}}


def vision_checks(action: str, options: dict) -> list:
    base = [linux(), ros_installed(), ros_tool("gz", "sudo apt install ros-jazzy-ros-gz"), display()]
    if vision_scene(options) == "ma52":
        return base + planner_assets()
    return base + [check for check in search_generated_checks(action, options) if check.name not in {c.name for c in base}
                   and not check.name.startswith("`rviz2`")]


def search_plan(action: str, options: dict, runs: Path) -> dict:
    """Room Search card. Like Vision, `scene` auto runs MA52 when it is provisioned, else the generated world,
    so the Home button works without the MA52 scene (it used to report "MA52 scene missing" and stop there)."""
    if action != "start":
        raise LaunchError(f"Unknown action {action}")
    scene = vision_scene(only(options, {"scene"}))
    if scene == "generated":
        plan = search_generated_plan(action, {}, runs)
        plan["record"]["scene"] = "generated"
        return plan
    return {"steps": [Step("search", ["bash", "start_search.sh"], cwd=PLANNER, stop_timeout_s=90)], "resources": ma52_resources(),
            "record": {"scene": "ma52", "sources": planner_sources(), "outputs": str(PLANNER / "mission_planner" / "outputs")}}


def search_checks(action: str, options: dict) -> list:
    if vision_scene(options) == "generated":
        return search_generated_checks(action, options)
    return [linux(), ros_installed(), ros_tool("gz", "sudo apt install ros-jazzy-ros-gz"),
            ros_tool("rviz2", "sudo apt install ros-jazzy-desktop"), display(), *planner_assets()]


def search_generated_plan(action: str, options: dict, runs: Path) -> dict:
    """Room search planner in generated worlds instead of MA52."""
    if action != "start":
        raise LaunchError(f"Unknown action {action}")
    only(options, set())
    # Use the same launcher but with --scene generated
    return {"steps": [Step("search", ["bash", "start_search.sh", "--scene", "generated"], cwd=PLANNER, stop_timeout_s=90)], 
            "resources": ma52_resources(),
            "record": {"sources": {**planner_sources(), "scene": "generated"}, 
                      "world_file": "mission_planner_handoff/current_others/runtime_project/world.sdf",
                      "outputs": str(PLANNER / "mission_planner" / "outputs"),
                      "model_scope": chameleon_scope(),
                      "note": "Uses generated world from world.sdf; detector trained on chameleons"}}


def search_generated_checks(action: str, options: dict) -> list:
    """Checks for generated-world planner: everything search needs plus world.sdf and the drone model."""
    return [linux(), ros_installed(), ros_tool("gz", "sudo apt install ros-jazzy-ros-gz"),
            ros_tool("rviz2", "sudo apt install ros-jazzy-desktop"), display(),
            path_check("Generated world", PLANNER / "current_others" / "runtime_project" / "world.sdf",
                       "Generate a world using World & Dataset or the Combined Mission"),
            path_check("Drone model", PLANNER / "current_others" / "runtime_project" / "drone.sdf",
                       "Copy drone.sdf to mission_planner_handoff/current_others/runtime_project/"),
            path_check("Inference environment `.venv-yolo`", PLANNER / ".venv-yolo" / "bin" / "python",
                       "bash handoff/tools/setup.sh (inside mission_planner_handoff)"),
            path_check("Checkpoint `chameleon_best.pt`", PLANNER / "model_weights" / "chameleon_best.pt",
                       "Train it with python3 train_target_detector.py, pin its SHA-256 in handoff/tools/provision.py, "
                       "then python3 handoff/tools/provision.py --chameleon-weights /path/to/best.pt "
                       "(inside mission_planner_handoff)")]


SLAM_PACKAGES = ("drone_measurements", "drone_frontend", "slam_backend", "drone_slam_sim")


def slam_plan(action: str, options: dict, runs: Path) -> dict:
    if action != "start":
        raise LaunchError(f"Unknown action {action}")
    options = only(options, {"loops", "gazebo_gui"})
    loops = integer(options, "loops", 0, 5, 1)
    gui = flag(options, "gazebo_gui", False)
    domain = ros_domains()["slam"]
    env = isolated(domain, "mission_control_slam")  # sim.launch.py keeps whatever partition it is given.
    return {"steps": [
        # Ground-truth TF is off so KISS-ICP and the SLAM backend own map -> drone1/odom -> drone1/base_link.
        Step("simulator", ["ros2", "launch", "drone_slam_sim", "sim.launch.py", "publish_gt_tf:=false", "rviz:=false",
                           f"gui:={'true' if gui else 'false'}", f"loops:={loops}"], ros=True, env=env),
        Step("slam", ["ros2", "launch", "slam_backend", "slam_stack.launch.py"], ros=True, delay_s=5, env=env),
        Step("rviz", ["rviz2", "-d", str(SLAM_RVIZ), "--ros-args", "-p", "use_sim_time:=true"], ros=True, delay_s=3, env=env),
    ], "resources": {f"ros-domain:{domain}", "gz-partition:mission_control_slam"},
        "record": {"loops": loops, "gazebo_gui": gui, "publish_gt_tf": False, "ros_domain": domain, "gz_partition": "mission_control_slam"}}


def slam_checks(action: str, options: dict) -> list:
    return [linux(), ros_installed(), ros_tool("gz", "sudo apt install ros-jazzy-ros-gz"), display(),
            built(*SLAM_PACKAGES), ros_package("kiss_icp", "ros-jazzy-kiss-icp"),
            ros_package("octomap_server", "ros-jazzy-octomap-server"), path_check("RViz layout", SLAM_RVIZ, "restore mission_control_slam.rviz")]


PX4_PACKAGES = ("drone_measurements", "drone_frontend", "slam_backend", "px4_msgs", "custom_action_interfaces", "drone_flight")
ACTION_TYPE = "custom_action_interfaces/action/TargetSetpointCoordinates"


def software_rendering() -> bool:
    """True on Linux with no GPU render node (/dev/dri/renderD*), e.g. the lab VM, where Gazebo renders with
    llvmpipe on the CPU. The PX4 and Combined cards then default to the light lidar (see px4_demo/start.py)."""
    return platform.system() == "Linux" and not any(Path("/dev/dri").glob("renderD*"))


def px4_dir(options: dict) -> Path:
    value = options.get("px4_dir", "")
    if value in (None, ""):
        # Match px4_demo/start.py's default checkout location, so the setup
        # check and launcher agree when the standard sibling checkout exists.
        return (ROOT.parent / "PX4-Autopilot").resolve()
    if not isinstance(value, str) or len(value) > 400 or "\0" in value:
        raise LaunchError("Give the path of the PX4-Autopilot checkout")
    return Path(value).expanduser().resolve()


def px4_grid_path(runs: Path) -> Path:
    """Where the PX4 card's grid_navigator writes its grid, drone and route for the page."""
    return runs / "px4_grid.json"


def px4_plan(action: str, options: dict, runs: Path) -> dict:
    if action == "start":
        options = only(options, {"px4_dir", "gazebo_gui", "slow_machine"})
        folder = px4_dir(options)
        slow = flag(options, "slow_machine", software_rendering())
        if not (folder / "Tools" / "simulation" / "gz").is_dir():
            raise LaunchError(f"PX4 Gazebo sources are missing from {folder}")
        gui = flag(options, "gazebo_gui", True)
        domain = ros_domains()["px4"]
        env = isolated(domain, None)  # px4_demo/start.py chooses its own Gazebo partition (robotics_starter_<pid>).
        return {"steps": [
            Step("px4_world", ["python3", "px4_demo/start.py", "--px4-dir", str(folder)] + ([] if gui else ["--no-gui"])
                 + (["--lidar", "light"] if slow else []),
                 ros=True, delay_s=1, stop_timeout_s=30, env=env),
            Step("slam", ["ros2", "launch", "slam_backend", "slam_stack.launch.py", "rviz:=false"], ros=True, delay_s=15, env=env),
            Step("rviz", ["rviz2", "-d", str(SLAM_RVIZ), "--ros-args", "-p", "use_sim_time:=true"], ros=True, delay_s=2, env=env),
            Step("navigator", ["ros2", "run", "drone_flight", "drone_flight"], ros=True, delay_s=5, env=env),
            # Click-a-cell navigation: A* on a 2D grid from the SLAM map, flown through the navigator.
            Step("grid", ["ros2", "run", "drone_flight", "grid_navigator", "--ros-args", "-p", "use_sim_time:=true",
                          "-p", f"snapshot_path:={px4_grid_path(runs)}"], ros=True, delay_s=1, env=env),
        ], "resources": {f"ros-domain:{domain}", "udp-port:8888", "px4-sitl:0"},
            "record": {"px4_dir": str(folder), "gazebo_gui": gui, "slow_machine": slow,
                       "lidar": "light" if slow else "full", "ros_domain": domain}}
    if action == "goal":
        options = only(options, {"x", "y", "z"})
        goal = {k: number(options, k, -100.0, 100.0, 0.0) for k in ("x", "y")}
        goal["z"] = number(options, "z", 0.2, 5.0, 1.0)
        text = "{x: %s, y: %s, z: %s}" % (goal["x"], goal["y"], goal["z"])
        domain = ros_domains()["px4"]
        # Sent in the PX4 demo's own domain; it uses no resource of its own.
        return {"steps": [Step("goal", ["ros2", "action", "send_goal", "/target_setpoint_coordinates", ACTION_TYPE, text, "--feedback"],
                               ros=True, stop_timeout_s=10, env=isolated(domain, None))], "resources": set(), "attach": "px4",
                "record": {"goal": goal, "ros_domain": domain}}
    if action in ("grid_goal", "grid_cancel"):
        domain = ros_domains()["px4"]
        if action == "grid_goal":
            options = only(options, {"x", "y"})
            x, y = (number(options, k, -100.0, 100.0, 0.0) for k in ("x", "y"))
            topic, kind = "/grid_navigator/goal", "geometry_msgs/msg/PointStamped"
            text = "{header: {frame_id: map}, point: {x: %s, y: %s, z: 0.0}}" % (x, y)
            record = {"goal": {"x": x, "y": y}, "ros_domain": domain}
        else:
            only(options, set())
            topic, kind, text, record = "/grid_navigator/cancel", "std_msgs/msg/Empty", "{}", {"ros_domain": domain}
        return {"steps": [Step(action, ["ros2", "topic", "pub", "--once", "-w", "1", topic, kind, text],
                               ros=True, stop_timeout_s=5, env=isolated(domain, None))],
                "resources": set(), "attach": "px4", "record": record}
    raise LaunchError(f"Unknown action {action}")


def px4_checks(action: str, options: dict) -> list:
    checks = [linux(), ros_installed(), ros_tool("gz", "sudo apt install ros-jazzy-ros-gz"), built(*PX4_PACKAGES)]
    if action == "start":
        agent = shutil.which("MicroXRCEAgent") or str(Path.home() / ".local" / "bin" / "MicroXRCEAgent")
        slow = software_rendering()
        checks.append(Check("Graphics", True, "no GPU found: the light lidar (256x16 at 5 Hz) is used by default" if slow
                            else "GPU render node found: the full lidar (512x64 at 10 Hz) is used by default"))
        checks += [Check("MicroXRCEAgent", Path(agent).is_file(), agent,
                         "Build the vendored ros2_ws/src/Micro-XRCE-DDS-Agent with CMake and install it"),
                   ros_package("octomap_server", "ros-jazzy-octomap-server"), display()]
        try:
            folder = px4_dir(options)
            checks.append(Check("PX4-Autopilot checkout", (folder / "Tools" / "simulation" / "gz").is_dir(), str(folder),
                                "Clone PX4-Autopilot v1.17.0 beside this repository, or enter its path"))
        except LaunchError as error:
            checks.append(Check("PX4-Autopilot checkout", False, str(error), "Enter the checkout path"))
    return checks


MISSION_RVIZ = ROOT / "mission_room_search.rviz"
ROOM_SPEC = re.compile(r"[A-Za-z0-9 _]{1,40}")


def mission_rooms(options: dict) -> str:
    """`rooms`: "all" or up to 12 room references (type, "type N", room id), e.g. ["bedroom", "kitchen 2"]."""
    rooms = options.get("rooms", "all")
    if rooms == "all":
        return "all"
    if (not isinstance(rooms, list) or not 1 <= len(rooms) <= 12
            or not all(isinstance(r, (str, int)) and ROOM_SPEC.fullmatch(str(r)) for r in rooms)):
        raise LaunchError('rooms must be "all" or a list of up to 12 room names or ids')
    return ",".join(str(r).strip() for r in rooms)


FLEET_RUN = re.compile(r"[0-9a-f]{32}")


def fleet_deployment(options: dict, runs: Path, drones: int) -> dict | None:
    """The evolved fleet plan named by `fleet_plan` (a Fleet Coordination run ID), checked for this fleet."""
    run_id = options.get("fleet_plan")
    if run_id in (None, ""):
        return None
    if not isinstance(run_id, str) or not FLEET_RUN.fullmatch(run_id):
        raise LaunchError("fleet_plan must be a Fleet Coordination run ID")
    path = runs / "evolution" / f"{run_id}.json"
    try:
        record = json.loads(path.read_text())
    except (OSError, ValueError):
        raise LaunchError("That Fleet Coordination run is not saved here") from None
    if record.get("state") != "finished" or not record.get("best") or "profiles" not in record["best"]["plan"]:
        raise LaunchError("That Fleet Coordination run has no finished plan to deploy (evolve again)")
    plan = record["best"]["plan"]
    if len(plan["drones"]) != drones:
        raise LaunchError(f"The plan is for {len(plan['drones'])} drones; choose {len(plan['drones'])} drones or evolve for {drones}")
    return {"source_run": run_id, "plan": plan, "hazards": record["config"]["hazards"],
            "validation": record["best"]["val"], "evolved": record.get("created")}


def combined_plan(action: str, options: dict, runs: Path) -> dict:
    if action not in ("setup", "mission"):
        raise LaunchError(f"Unknown action {action}")
    mission = action == "mission"
    options = only(options, WORLD_OPTIONS | {"drones", "gazebo_gui", "px4_dir", "slow_machine"}
                   | ({"rooms", "fleet_plan", "simulated_failures", "detector", "mode", "full_search"} if mission else set()))
    rooms = mission_rooms(options) if mission else None
    # Mission Control's live view (mission_live_feed.py) and the chameleon YOLO detector on the drone cameras.
    detector = flag(options, "detector", True) if mission else False
    # explore (default): the drones know only how many targets are hidden and explore the building from their own
    # SLAM map, stopping when every target is found (or, in full search, when nothing is left). rooms: the earlier
    # mission, with room tasks planned on the generated world.
    mode = options.get("mode", "explore") if mission else None
    if mission and mode not in ("explore", "rooms"):
        raise LaunchError("mode must be explore or rooms")
    full_search = flag(options, "full_search", False) if mission else False
    if mission and mode == "explore" and not detector and not full_search:
        raise LaunchError("An exploration mission stops when the detector has found every target: turn the "
                          "detector on, or choose full search")
    drones = choice(options, "drones", (1, 3), 3)
    deployment = fleet_deployment(options, runs, drones) if mission else None
    if deployment is not None:
        # Off by default: a full map run with every drone; only real crashes and the battery take drones out.
        deployment["simulated_failures"] = flag(options, "simulated_failures", False)
    slow = flag(options, "slow_machine", software_rendering())
    # The mission defaults to headless Gazebo on a slow machine: three PX4 drones are only fast enough
    # there without the Gazebo window (RViz still shows the map, paths and coverage).
    gui = flag(options, "gazebo_gui", not (mission and slow))
    folder = px4_dir(options)
    world = world_plan("generate", {**{k: v for k, v in options.items() if k not in ("drones", "gazebo_gui", "px4_dir", "slow_machine", "rooms", "fleet_plan", "simulated_failures", "detector", "mode", "full_search")},
                                    "use_for_simulator": True}, runs)
    setup_id = secrets.token_hex(8)
    record = {"setup_id": setup_id, "kind": "combined-setup", "created": datetime.now(timezone.utc).isoformat(),
              "world": world["record"], "fleet": {"drones": drones, "launcher": "px4_demo/start.py",
              "px4_dir": str(folder), "gazebo_gui": gui, "slow_machine": slow, "lidar": "light" if slow else "full"},
              "mission_runner": (("room_mission_node.py --mode explore: frontier exploration and camera search of an unknown "
                                  "building from the drones' own SLAM map" if mode == "explore" else
                                  "room_mission_node.py --mode rooms: FleetCoordinator SEARCH_ROOM tasks on the known floor plan")
                                 if mission else "PX4 + multi-drone SLAM sensor stack; task execution is not connected"),
              "missing": COMBINED_GAP}
    if mission:
        run_id = f"mission-{datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')}-{setup_id[:6]}"
        record.update(kind="combined-mission", rooms=rooms, mission_run=run_id,
                      mission_record=str(runs / "missions" / run_id / "mission.json"),
                      live_dir=str(runs / "missions" / run_id / "live"), detector=detector, mode=mode,
                      full_search=full_search)
        if deployment is not None:
            # Mission control flies the evolved plan: roles, risk profiles and rules (fleet_deploy.py).
            mission_folder = runs / "missions" / run_id
            mission_folder.mkdir(parents=True, exist_ok=True)
            (mission_folder / "deployment.json").write_text(json.dumps(deployment, indent=1))
            record.update(deployment=str(mission_folder / "deployment.json"), fleet_plan=deployment["source_run"])
    domain = ros_domains()["combined"]
    record["fleet"]["ros_domain"] = domain
    px4_resources = {f"px4-sitl:{index}" for index in range(drones)}
    # The PX4 launcher owns its Gazebo partition and the XRCE agent. SLAM joins
    # the same ROS domain and reads exact spawn poses from the generated world.
    return {"steps": world["steps"] + [
                Step("px4_fleet", ["python3", "px4_demo/start.py", "--drones", str(drones),
                                    "--world", "world.sdf", "--px4-dir", str(folder)]
                     + ([] if gui else ["--no-gui"]) + (["--lidar", "light"] if slow else []),
                     ros=True, delay_s=1, stop_timeout_s=30,
                     env=isolated(domain, None)),
                # On a slow machine three drones' map scans (2 Hz each) cost about a core; 2 s is enough
                # for the OctoMap the navigators avoid (the fleet flies at most 1 m/s).
                Step("multi_drone_slam", ["python3", "px4_demo/launch_generated_slam.py",
                                           "--world", "world.sdf", "--drones", str(drones),
                                           "--px4-height-fusion"] + (["--map-scan-period", "2"] if slow else []),
                     ros=True, delay_s=20,
                     stop_timeout_s=20, env=isolated(domain, None)),
                *[
                    Step(
                        f"navigation_{index + 1}",
                        ["ros2", "run", "drone_flight", "drone_flight", "--ros-args",
                         "-r", f"__ns:=/drone{index + 1}",
                         "-p", f"base_frame:=drone{index + 1}/base_link",
                         "-p", f"pose_topic:=/mission_planner/drone{index + 1}/slam_pose",
                         "-p", f"status_topic:={('/fmu' if index == 0 else f'/px4_{index}/fmu')}/out/vehicle_status_v1",
                         "-p", f"offboard_mode_topic:={('/fmu' if index == 0 else f'/px4_{index}/fmu')}/in/offboard_control_mode",
                         "-p", f"trajectory_setpoint_topic:={('/fmu' if index == 0 else f'/px4_{index}/fmu')}/in/trajectory_setpoint",
                         "-p", f"vehicle_command_topic:={('/fmu' if index == 0 else f'/px4_{index}/fmu')}/in/vehicle_command",
                         # Teammates' poses: drone_flight treats them as obstacles and gives way (no other deconfliction).
                         "-p", "peer_pose_topics:=" + ",".join(f"/mission_planner/drone{peer + 1}/slam_pose"
                                                            for peer in range(drones) if peer != index)],
                        ros=True, delay_s=2, stop_timeout_s=20,
                        env=isolated(domain, None))
                    for index in range(drones)
                ],
                *([
                    Step("rviz", ["rviz2", "-d", str(MISSION_RVIZ)], ros=True, delay_s=2, stop_timeout_s=10,
                         env=isolated(domain, None)),
                    # Waits for poses itself; navigators refuse goals until SLAM poses are fresh.
                    Step("room_mission", ["python3", "room_mission_node.py", "--world", "world.sdf",
                                          "--drones", str(drones), "--mode", mode, "--run-id", run_id,
                                          "--out", str(runs / "missions" / run_id)]
                         + (["--rooms", rooms] if mode == "rooms" else [])
                         + (["--full-search"] if full_search else [])
                         + (["--deployment", str(runs / "missions" / run_id / "deployment.json")] if deployment else []),
                         ros=True, delay_s=30, stop_timeout_s=15, env=isolated(domain, None)),
                    # Mission Control's live view: Gazebo truth, the OctoMap, cameras, mission state; recorded.
                    Step("live_feed", ["python3", "mission_live_feed.py", "--world", "world.sdf",
                                       "--drones", str(drones), "--out", str(runs / "missions" / run_id / "live"),
                                       "--mission", str(runs / "missions" / run_id / "mission.json")],
                         ros=True, delay_s=1, stop_timeout_s=10, env=isolated(domain, None)),
                    *([Step("target_detector", [str(PLANNER / ".venv-yolo" / "bin" / "python"),
                                                "mission_target_detector.py", "--drones", str(drones)],
                            ros=True, delay_s=1, stop_timeout_s=10, env=isolated(domain, None))] if detector else []),
                ] if mission else []),
            ], "resources": {"file:world.sdf", f"ros-domain:{domain}", "udp-port:8888", *px4_resources},
            "record": record, "save_setup": True}


def combined_checks(action: str, options: dict) -> list:
    checked = only(options, WORLD_OPTIONS | {"drones", "gazebo_gui", "px4_dir", "slow_machine", "rooms", "fleet_plan",
                                             "simulated_failures", "detector", "mode", "full_search"})
    checks = px4_checks("start", {"px4_dir": str(px4_dir(checked))})
    if action == "mission":  # RViz shows the mission, so the desktop stays required even with headless Gazebo
        checks += [path_check("Room-search mission node", ROOT / "room_mission_node.py", "restore room_mission_node.py"),
                   path_check("Mission RViz layout", MISSION_RVIZ, "restore mission_room_search.rviz"),
                   path_check("Mission Control live feed", ROOT / "mission_live_feed.py", "restore mission_live_feed.py")]
        if flag(checked, "detector", True):
            checks += [path_check("Inference environment `.venv-yolo`", PLANNER / ".venv-yolo" / "bin" / "python",
                                  "bash handoff/tools/setup.sh (inside mission_planner_handoff)"),
                       path_check("Chameleon detector weights", PLANNER / "model_weights" / "chameleon_best.pt",
                                  "restore mission_planner_handoff/model_weights/chameleon_best.pt")]
    elif not flag(checked, "gazebo_gui", True):
        checks = [check for check in checks if check.name != "Graphical desktop"]
    return checks


COMBINED_GAP = ("The final mission explores an unknown building: the drones know only how many targets are hidden. "
                "They map it from their own OctoMap and lidar, fly to frontiers and camera-search viewpoints, confirm "
                "chameleon YOLO sightings from two viewpoints, and fly home when all targets are found (full search: "
                "when nothing reachable is left). Doorways and corridors too narrow to pass in are flown one drone at "
                "a time. Still open in Gazebo: missions find 1 of 3-4 targets so far, about one drone is lost per run, "
                "and with YOLO on the CPU the simulation runs at about 0.4x real time. The known-floor-plan room "
                "search is kept as the 'rooms' mode.")


DEMOS = {
    # World actions are separate slots: a preview/generate does not wait for a dataset capture, for example.
    "world": {"title": "World & Dataset", "owner": "Alex", "plan": world_plan, "checks": world_checks, "independent_actions": True,
              "actions": ["generate", "view", "dataset", "control_panel"],
              "entry": "generate_world.py, capture_dataset.py, control_panel.py"},
    "vision": {"title": "Vision", "owner": "Ma", "plan": vision_plan, "checks": vision_checks, "actions": ["start"],
               "ready": r"supervisor are ready",
               "entry": "mission_planner_handoff/run_ma52.sh (MA52), or main.py run --scene generated when MA52 is not provisioned"},
    "search": {"title": "Room Search", "owner": "Fan", "plan": search_plan, "checks": search_checks, "actions": ["start"],
               "ready": r"MANUAL READY",
               "entry": "mission_planner_handoff/start_search.sh (MA52), or --scene generated when MA52 is not provisioned"},
    "search_generated": {"title": "Room Search (generated world)", "owner": "Fan", "plan": search_generated_plan, 
                        "checks": search_generated_checks, "actions": ["start"],
                        "ready": r"MANUAL READY", "entry": "mission_planner_handoff/start_search.sh --scene generated"},
    "slam": {"title": "SLAM", "owner": "Ahmad", "plan": slam_plan, "checks": slam_checks, "actions": ["start"],
             "entry": "ros2 launch drone_slam_sim sim.launch.py + ros2 launch slam_backend slam_stack.launch.py"},
    "px4": {"title": "PX4 Navigation", "owner": "Abdal", "plan": px4_plan, "checks": px4_checks, "actions": ["start", "goal", "grid_goal", "grid_cancel"],
            "ready": r"Started 1 drone", "entry": "px4_demo/start.py + drone_flight"},
    "combined": {"title": "Combined Mission", "owner": "Team", "plan": combined_plan, "checks": combined_checks,
                 "actions": ["setup", "mission"],
                 "entry": "px4_demo/start.py + multi_slam_stack.launch.py; mission: + room_mission_node.py (exploration and target search)"},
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
def process_table() -> dict[int, tuple[int, int]]:
    """pid -> (parent pid, start time in clock ticks) of every live process, from /proc (empty off Linux)."""
    table = {}
    try:
        entries = list(Path("/proc").iterdir())
    except OSError:
        return table
    for entry in entries:
        if not entry.name.isdigit():
            continue
        try:
            stat = (entry / "stat").read_text()
            fields_after_name = stat[stat.rindex(")") + 2:].split()
            if fields_after_name[0] == "Z":  # exited, waiting to be reaped: nothing left to stop
                continue
            table[int(entry.name)] = (int(fields_after_name[1]), int(fields_after_name[19]))
        except (OSError, ValueError, IndexError):
            continue
    return table


def descendants(root: int, table: dict[int, tuple[int, int]]) -> set[tuple[int, int]]:
    """(pid, start time) of every process below root, whatever process group or session it moved to."""
    children: dict[int, list[int]] = {}
    for pid, (parent, _) in table.items():
        children.setdefault(parent, []).append(pid)
    found, todo = set(), list(children.get(root, []))
    while todo:
        pid = todo.pop()
        found.add((pid, table[pid][1]))
        todo.extend(children.get(pid, []))
    return found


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
        # Every process ever seen below a step, as (pid, start time). px4_demo/start.py starts the ROS bridge,
        # XRCE agent and static TFs with start_new_session, and Gazebo's server leaves the group too, so
        # killing each step's process group missed them: Stop left `gz sim` and the bridge running
        # (ThinkBook, 2026-11-22/23). stop_launch ends the ones that escaped.
        self.descendants: set[tuple[int, int]] = set()
        self.descendants_scanned = 0.0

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


ACTIVE = ("starting", "running", "stopping")


class LaunchManager:
    """Start, watch and stop the demos.

    Each launch occupies one slot (the demo, or demo:action for demos whose actions are
    independent), so the same thing cannot start twice. Launches in different slots run
    together unless their plans name a shared resource (see RESOURCE_TEXT).
    """
    def __init__(self, runs: Path, demos: dict | None = None):
        self.runs = runs
        self.folder = runs / "launches"
        self.demos = demos if demos is not None else DEMOS
        self.lock = Lock()
        self.launches = {}  # slot -> latest Launch in that slot
        self.latest = {}    # demo -> latest Launch of that demo (any slot), for the demo page

    def slot(self, demo: str, action: str, plan: dict) -> str:
        if plan.get("attach"):
            return f"{plan['attach']}:{action}"
        return f"{demo}:{action}" if self.demos[demo].get("independent_actions") else demo

    def title(self, launch: "Launch") -> str:
        spec = self.demos[launch.demo]
        return f"{spec['title']} ({launch.action})" if spec.get("independent_actions") or launch.plan.get("attach") else spec["title"]

    def active(self, launch: "Launch | None") -> bool:
        """Starting, running or stopping, or any of its processes still alive."""
        launch = self._refresh(launch)
        return bool(launch) and (launch.state in ACTIVE or any(self._group_alive(p) for p in launch.processes.values()))

    def conflicts(self, plan: dict) -> list:
        """Active launches that share a resource with this plan, with the shared resources."""
        wanted = set(plan.get("resources", ()))
        found = []
        for launch in self.launches.values():
            shared = wanted & set(launch.plan.get("resources", ()))
            if shared and self.active(launch):
                found.append((launch, sorted(shared)))
        return found

    def checks(self, demo: str, action: str, options: dict) -> list:
        spec = self._spec(demo, action)
        return spec["checks"](action, options if isinstance(options, dict) else {})

    def status(self) -> dict:
        with self.lock:
            out = {}
            for name, spec in self.demos.items():
                launch = self.latest.get(name)
                checks = [asdict(c) for c in spec["checks"](spec["actions"][0], {})]
                out[name] = {"title": spec["title"], "owner": spec["owner"], "actions": spec["actions"], "entry": spec.get("entry"),
                             "checks": checks, "ready": all(c["ok"] for c in checks),
                             "launch": self._refresh(launch).summary() if launch else None}
            if self.demos is DEMOS:
                out["vision"]["model_scope"] = model_scope() if vision_scene({}) == "ma52" else chameleon_scope()
                out["vision"]["scene"] = vision_scene({})
                out["search_generated"]["model_scope"] = chameleon_scope()
                out["search"]["sources"] = planner_sources()
                out["search"]["scene"] = vision_scene({})
                out["search"]["model_scope"] = model_scope() if vision_scene({}) == "ma52" else chameleon_scope()
                out["combined"]["gap"] = COMBINED_GAP
                out["px4"]["software_rendering"] = out["combined"]["software_rendering"] = software_rendering()
                goal = self.launches.get("px4:goal")
                out["px4"]["goal"] = self._refresh(goal).summary() if goal else None
                out["policy"] = {"ros_domains": ros_domains(),
                                 "active": [{"slot": slot, "title": self.title(l), "resources": sorted(l.plan.get("resources", ()))}
                                            for slot, l in self.launches.items() if self.active(l)]}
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
                    raise RuntimeError(f"Start {self.demos[attach]['title']} before sending a waypoint")
            slot = self.slot(demo, action, plan)
            current = self.launches.get(slot)
            if self.active(current):
                what = "A waypoint goal" if attach else self.title(current)
                raise RuntimeError(f"{what} is already {current.state}. Wait for it to finish or stop it first.")
            clashes = self.conflicts(plan)
            if clashes:
                name = f"{spec['title']} ({action})" if spec.get("independent_actions") else spec["title"]
                reasons = "; ".join(f"{self.title(other)} is {other.state} and also uses "
                                    + ", ".join(describe_resource(r) for r in shared) for other, shared in clashes)
                raise RuntimeError(f"{name} cannot start alongside the running demo: {reasons}. Stop it first.")
            launch = Launch(demo, action, plan, self.folder)
            self.launches[slot] = launch
            if not attach:
                self.latest[demo] = launch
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
            self._remember_descendants(launch)
            # A step is alive while anything in its process group is (see stop_launch).
            alive = [p for p in launch.processes.values() if self._group_alive(p)]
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
                if launch.state in ("finished", "failed") and self._escaped(launch):
                    Thread(target=self._stop_escaped, args=(launch,), daemon=True).start()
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

    def find(self, key: str) -> "Launch | None":
        """A slot (world:dataset, px4:goal) or a demo name (its latest launch)."""
        return self.launches.get(key) or self.latest.get(key)

    def stop(self, key: str, action: str | None = None) -> dict:
        with self.lock:
            if action is not None:
                launch = self.launches.get(f"{key}:{action}") or self.launches.get(key)
            else:
                launch = self.launches.get(key) if ":" in key else self.latest.get(key)
                if key in self.demos and not self.active(launch):
                    # Stop whichever launch of this demo is still active (independent actions).
                    launch = next((l for l in self.launches.values() if l.demo == key and not l.plan.get("attach") and self.active(l)), launch)
            launch = self._refresh(launch)
        if launch is None or not self.active(launch) or launch.stop_requested:
            raise RuntimeError("Nothing from this demo is running")
        Thread(target=self.stop_launch, args=(launch,), daemon=True).start()
        return launch.summary()

    @staticmethod
    def _remember_descendants(launch: Launch, every_s: float = 2.0) -> None:
        """Add the current descendants of each step to launch.descendants (at most every every_s)."""
        now = time.monotonic()
        if now - launch.descendants_scanned < every_s:
            return
        launch.descendants_scanned = now
        table = process_table()
        for process in launch.processes.values():
            launch.descendants |= descendants(process.pid, table)

    @staticmethod
    def _escaped(launch: Launch) -> list[int]:
        """Remembered descendants that are still running (same pid and start time)."""
        table = process_table()
        return [pid for pid, start in launch.descendants if table.get(pid, (None, None))[1] == start]

    def _stop_escaped(self, launch: Launch, wait: float = 5.0) -> None:
        """SIGTERM, then SIGKILL, the launch's descendants that outlived their process groups."""
        for sig in (signal.SIGTERM, signal.SIGKILL):
            alive = self._escaped(launch)
            if not alive:
                return
            try:
                with (launch.folder / "stop.log").open("a") as log:
                    log.write(f"{datetime.now(timezone.utc).isoformat()} {sig.name} to processes that left their "
                              f"step's process group: {sorted(alive)}\n")
            except OSError:
                pass
            for pid in alive:
                try:
                    os.kill(pid, sig)
                except (ProcessLookupError, PermissionError):
                    pass
            deadline = time.monotonic() + wait
            while time.monotonic() < deadline and self._escaped(launch):
                time.sleep(0.1)

    def stop_launch(self, launch: Launch) -> None:
        """Ctrl+C each process group, newest first, then escalate only after the launcher's own timeout."""
        with launch.lock:
            launch.stop_requested = True
            if launch.state in ("starting", "running"):
                launch.state = "stopping"
            launch.descendants_scanned = 0.0
            self._remember_descendants(launch)
        for step in reversed(launch.plan["steps"]):
            process = launch.processes.get(step.name)
            # Each step runs in its own process group (start_new_session). Escalate until the whole group is
            # gone, not just its leader: `ros2 run` exits on Ctrl+C while the node it started (drone_flight)
            # can hang in shutdown and ignore SIGINT/SIGTERM. Left running, that stale navigator answered the
            # next PX4 launch's waypoint goals (lab VM, 2026-11-22).
            if process is None or not self._group_alive(process):
                continue
            for sig, wait in ((signal.SIGINT, step.stop_timeout_s), (signal.SIGTERM, 10), (signal.SIGKILL, 5)):
                try:
                    os.killpg(process.pid, sig)
                except (ProcessLookupError, PermissionError):
                    break
                if self._group_exits(process, wait):
                    break
        self._stop_escaped(launch)
        with launch.lock:
            launch.exit_codes.update({n: p.poll() for n, p in launch.processes.items()})
            if launch.state == "stopping":
                launch.state, launch.detail = "stopped", "stopped from Mission Control"

    @staticmethod
    def _group_alive(process: subprocess.Popen) -> bool:
        """True while any process in the step's group (pgid = leader pid) still exists."""
        process.poll()  # reap an exited leader so it no longer counts as a member
        try:
            os.killpg(process.pid, 0)
            return True
        except ProcessLookupError:
            return False
        except PermissionError:
            return True

    @classmethod
    def _group_exits(cls, process: subprocess.Popen, wait: float) -> bool:
        deadline = time.monotonic() + wait
        while time.monotonic() < deadline:
            if not cls._group_alive(process):
                return True
            time.sleep(0.1)
        return not cls._group_alive(process)

    def stop_all(self) -> None:
        for launch in list(self.launches.values()):
            if self.active(launch) and not launch.stop_requested:
                self.stop_launch(launch)

    def log(self, demo: str, step: str | None) -> dict:
        with self.lock:
            launch = self._refresh(self.find(demo))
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
        out = {}
        if launch.demo in ("world", "combined") and "generate" in text:
            summary = re.search(r"Wrote (.+?) with (\d+) rooms, (\d+) doors and (\d+) walls \(seed (\d+)\)", text["generate"])
            if summary:
                out = {"world_file": summary.group(1), "rooms": int(summary.group(2)), "doors": int(summary.group(3)),
                       "seed": int(summary.group(5))}
        if launch.demo == "combined" and record.get("mission_record"):
            # The live mission record (room_mission_node), with mission control's state for a deployed fleet plan.
            try:
                mission = json.loads(Path(record["mission_record"]).read_text())
                out["mission"] = {k: mission.get(k) for k in ("t", "finished", "tasks", "drones", "notes", "mission_control")}
            except (OSError, ValueError):
                out["mission"] = None
            out["fleet_plan"] = record.get("fleet_plan")
        return out

    def goal_log(self) -> dict | None:
        launch = self.launches.get("px4:goal")
        if not launch:
            return None
        return self.log("px4:goal", None)
