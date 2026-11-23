"""Launch the furnished Gazebo world, ROS bridge, and flight supervisors."""

from __future__ import annotations

import fcntl
import json
import os
import re
import shutil
import signal
import subprocess
import tempfile
import time
import uuid
import xml.etree.ElementTree as ET
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions

from .camera_compat import CameraCompatibilityNode, camera_frame_names
from .common import LOG_ROOT, PROJECT_ROOT, RUNTIME_ROOT, sha256_file, utc_now, write_json_atomic
from .supervisor import FlightSupervisor


WORLD_CHOICES = {
    "generated": RUNTIME_ROOT / "world.sdf",
    "camera-positive": RUNTIME_ROOT / "world_camera_test.sdf",
    "camera-negative": RUNTIME_ROOT / "world_camera_negative_test.sdf",
}


def relocate_model_uris(tree: ET.ElementTree, repo_root: Path = PROJECT_ROOT.parent) -> list[tuple[str, str]]:
    """Point absolute model paths written by another checkout at this checkout's models/ folder.

    generate_world.py writes local props and targets as absolute paths. A world generated on the lab
    VM (/mnt/robotics/...) or the Mac and synced to another machine then fails to load in Gazebo
    ("Parser configurations requested resolved uris ... Failed to load a world"). Paths that exist
    are left alone. Returns the (old, new) pairs that were changed.
    """
    moved = []
    for uri in tree.iter("uri"):
        text = (uri.text or "").strip()
        if not text.startswith("/") or "/models/" not in text or Path(text).exists():
            continue
        local = repo_root / "models" / text.rsplit("/models/", 1)[1]
        if local.exists():
            uri.text = str(local)
            moved.append((text, str(local)))
    return moved


def make_world(model_path: Path, count: int, source_world: Path) -> ET.ElementTree:
    """Insert copied drone models into a selected full-furniture world."""
    tree = ET.parse(source_world)
    relocate_model_uris(tree)
    world = tree.getroot().find("world")
    model = ET.parse(model_path).getroot().find("model")
    if world is None or model is None or model.get("name") != "drone_0":
        raise ValueError("Invalid world or drone SDF structure")
    if any((m.get("name") or "").startswith("drone_") for m in world.findall("model")):
        raise ValueError("The selected world already contains a drone. Refusing a duplicate spawn.")
    includes = world.findall("include")
    if len(includes) < 10:
        raise ValueError("Launch refused. The selected world does not match the verified furnished scene.")
    template = ET.tostring(model, encoding="unicode")
    spawns = {frame.get("name"): frame.findtext("pose") for frame in world.findall("frame")}
    for index in range(count):
        pose = spawns.get(f"drone_spawn_{index}")
        if pose is None:
            raise ValueError(f"Furnished world is missing drone_spawn_{index}")
        drone = ET.fromstring(template.replace("drone_0", f"drone_{index}"))
        drone_pose = drone.find("pose")
        if drone_pose is None:
            raise ValueError("Drone model is missing its pose")
        drone_pose.text = pose
        world.append(drone)
    return tree


def bridge_topics(count: int) -> list[str]:
    topics = ["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"]
    remaps: list[str] = []
    for index in range(count):
        namespace = f"/drone_{index}"
        for suffix, ros_type, gz_type, direction in (
            ("gazebo/command/twist", "geometry_msgs/msg/Twist", "Twist", "]"),
            ("enable", "std_msgs/msg/Bool", "Boolean", "]"),
            ("odom", "nav_msgs/msg/Odometry", "Odometry", "["),
            ("scan", "sensor_msgs/msg/LaserScan", "LaserScan", "["),
            ("image", "sensor_msgs/msg/Image", "Image", "["),
            ("camera_info", "sensor_msgs/msg/CameraInfo", "CameraInfo", "["),
        ):
            topics.append(f"{namespace}/{suffix}@{ros_type}{direction}gz.msgs.{gz_type}")
        remaps += [
            "-r",
            f"{namespace}/gazebo/command/twist:=/manual_control/drone_{index}/actuator/cmd_vel",
            "-r",
            f"{namespace}/enable:=/manual_control/drone_{index}/actuator/enable",
            "-r",
            f"{namespace}/odom:=/evaluation/drone_{index}/ground_truth",
        ]
    return topics + ["--ros-args"] + remaps


def fixed_camera_information(model_path: Path) -> dict[str, Any]:
    """Read the fixed RGB camera contract from the model used for this run."""
    model = ET.parse(model_path).getroot().find("model")
    if model is None:
        raise ValueError(f"No drone model in SDF: {model_path}")
    parent_link = "base_link"
    sensor = model.find(f"link[@name='{parent_link}']/sensor[@name='rgbcam']")
    if sensor is None or sensor.get("type") != "camera":
        raise ValueError(f"Missing fixed RGB camera rgbcam: {model_path}")

    def required_text(path: str) -> str:
        value = sensor.findtext(path)
        if value is None or not value.strip():
            raise ValueError(f"rgbcam is missing {path}: {model_path}")
        return value.strip()

    pose = [float(value) for value in required_text("pose").split()]
    if len(pose) != 6:
        raise ValueError(f"rgbcam pose requires six XYZ/RPY values: {model_path}")
    topic = required_text("topic")
    camera_info_topic = required_text("camera/camera_info_topic")
    optical_frame_id = required_text("camera/optical_frame_id")
    gz_frame_id = required_text("gz_frame_id")
    near_clip = float(required_text("camera/clip/near"))
    far_clip = float(required_text("camera/clip/far"))
    image_format = sensor.findtext("camera/image/format", default="R8G8B8").strip()
    frames = camera_frame_names(0)
    joints = model.findall("joint")
    joint_text = " ".join(
        f"{joint.get('name', '')} {joint.findtext('parent', '')} {joint.findtext('child', '')}"
        for joint in joints
    ).lower()
    return {
        "parent_link": parent_link,
        "sensor_name": "rgbcam",
        "pose_xyz_rpy": pose,
        "topic_template": topic.replace("drone_0", "drone_N"),
        "camera_info_topic_template": camera_info_topic.replace("drone_0", "drone_N"),
        "image_frame_id_template": gz_frame_id.replace("drone_0", "drone_N"),
        "camera_info_frame_id_template": optical_frame_id.replace("drone_0", "drone_N"),
        "base_frame_template": frames["base"].replace("drone_0", "drone_N"),
        "sensor_frame_template": frames["sensor"].replace("drone_0", "drone_N"),
        "optical_frame_template": frames["optical"].replace("drone_0", "drone_N"),
        "width": int(required_text("camera/image/width")),
        "height": int(required_text("camera/image/height")),
        "image_format": image_format,
        "horizontal_fov_rad": float(required_text("camera/horizontal_fov")),
        "near_clip_m": near_clip,
        "far_clip_m": far_clip,
        "update_rate_hz": float(required_text("update_rate")),
        "camera_info_source": "Gazebo camera sensor via ros_gz_bridge",
        "physical_calibration_performed": False,
        "optical_frame_semantics": "+Z forward, +X right, +Y down",
        "gimbal_or_camera_joint": any(
            token in joint_text for token in ("camera", "rgbcam", "gimbal")
        ),
    }


def _world_information(selection: str, source: Path, launched: Path) -> dict[str, Any]:
    root = ET.parse(source).getroot()
    world = root.find("world")
    if world is None:
        raise ValueError(f"No world element in SDF: {source}")
    seed = 9
    header_seed = None
    # Generated SDFs carry their authoritative seed in the provenance header.
    # A neighboring sidecar can be stale after a world is copied or edited, so
    # use it only for legacy scenes without that header.
    try:
        header = "\n".join(source.read_text(encoding="utf-8").splitlines()[:3])
        match = re.search(r"<!--\s*generate_world\.py v[^:]+:\s*seed=(\d+)\s+[^>]*-->", header)
        if match:
            header_seed = int(match.group(1))
            seed = header_seed
    except OSError:
        pass
    sidecar = source.with_suffix(".json")
    if sidecar.exists() and header_seed is None:
        try:
            seed = json.loads(sidecar.read_text(encoding="utf-8")).get("seed", seed)
        except (OSError, json.JSONDecodeError):
            pass
    return {
        "selection": selection,
        "scene": world.get("name", "unknown"),
        "seed": seed,
        "source_file": str(source),
        "source_sha256": sha256_file(source),
        "launched_file": str(launched),
        "launched_file_sha256": sha256_file(launched),
        "furniture_include_count": len(world.findall("include")),
        "drone_model_file": str(RUNTIME_ROOT / "drone.sdf"),
        "drone_model_sha256": sha256_file(RUNTIME_ROOT / "drone.sdf"),
        "fixed_camera": fixed_camera_information(RUNTIME_ROOT / "drone.sdf"),
    }


def _run_id() -> str:
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S_%fZ")
    return f"run_{stamp}_{uuid.uuid4().hex[:8]}"


def _process_table() -> dict[int, tuple[int, str]]:
    """pid -> (parent pid, start time) from /proc (Linux)."""
    table = {}
    for entry in Path("/proc").iterdir():
        if not entry.name.isdigit():
            continue
        try:
            fields = (entry / "stat").read_text().rsplit(")", 1)[1].split()
        except (OSError, IndexError):
            continue
        table[int(entry.name)] = (int(fields[1]), fields[19])
    return table


def descendants(pid: int) -> list[tuple[int, str]]:
    """(pid, start time) of every live descendant of pid."""
    table = _process_table()
    children: dict[int, list[int]] = {}
    for child, (parent, _) in table.items():
        children.setdefault(parent, []).append(child)
    found, stack = [], list(children.get(pid, []))
    while stack:
        child = stack.pop()
        found.append((child, table[child][1]))
        stack.extend(children.get(child, []))
    return found


def stop_escaped(snapshot: list[tuple[int, str]], timeout: float = 3.0) -> list[int]:
    """SIGTERM, then SIGKILL, processes from a descendants() snapshot that are still alive.

    `gz sim` starts its server in its own process group, so killing the launcher's group missed it,
    and Gazebo Harmonic's server can hang on shutdown ignoring SIGINT/SIGTERM (ThinkBook, 2026-11-23:
    "gz sim server" left running after Stop, reparented to the container's init). The start time
    guards against signalling a reused PID. Returns the PIDs that had to be signalled.
    """
    def alive() -> list[int]:
        table = _process_table()
        return [pid for pid, start in snapshot if pid in table and table[pid][1] == start]

    left = alive()
    for sig in (signal.SIGTERM, signal.SIGKILL):
        for pid in left:
            try:
                os.kill(pid, sig)
            except ProcessLookupError:
                pass
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and alive():
            time.sleep(0.1)
        if not alive():
            break
    return left


def _terminate_process_group(process: subprocess.Popen[Any], timeout: float = 3.0) -> None:
    pgid = process.pid
    try:
        os.killpg(pgid, signal.SIGTERM)
    except ProcessLookupError:
        try:
            process.wait(timeout=0.1)
        except (subprocess.TimeoutExpired, ChildProcessError):
            pass
        return
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        # poll() reaps an exited launcher so a zombie group leader does not consume the full timeout.
        process.poll()
        try:
            os.killpg(pgid, 0)
        except ProcessLookupError:
            break
        time.sleep(0.1)
    else:
        try:
            os.killpg(pgid, signal.SIGKILL)
        except ProcessLookupError:
            pass
    try:
        process.wait(timeout=3.0)
    except subprocess.TimeoutExpired as exc:
        raise RuntimeError(
            f"Process group {pgid} is still present after SIGKILL. Check for uninterruptible processes."
        ) from exc
    except ChildProcessError:
        pass


def run_simulation(args: Any, project_config: dict[str, Any]) -> int:
    """Run one isolated project simulation and retain ownership of its children."""
    if not shutil.which("gz") or not shutil.which("ros2"):
        raise RuntimeError("Missing gz or ros2. Source /opt/ros/jazzy/setup.bash first.")
    scene_selection = getattr(args, "scene", "legacy")
    if scene_selection in {"ma", "ma52"}:
        if scene_selection == "ma":
            from .ma_scene import SCENE_WORLD
        else:
            from .ma52_scene import SCENE_WORLD
        if args.world != "generated":
            raise ValueError(f"--scene {scene_selection} cannot be combined with a legacy camera test world")
        source_world = SCENE_WORLD.resolve()
    elif scene_selection == "generated":
        if args.world != "generated":
            raise ValueError("--scene generated requires --world generated (or omit --world)")
        source_world = (getattr(args, "world_file", None) or WORLD_CHOICES["generated"]).resolve()
    else:
        if getattr(args, "world_file", None) is not None:
            raise ValueError("--world-file is only supported with --scene generated")
        source_world = WORLD_CHOICES[args.world].resolve()
    model_path = (RUNTIME_ROOT / "drone.sdf").resolve()
    for path in (source_world, model_path):
        if not path.is_file():
            raise RuntimeError(f"Missing runtime asset: {path}")
    LOG_ROOT.mkdir(parents=True, exist_ok=True)
    lock_path = LOG_ROOT / "simulate.lock"
    lock_handle = lock_path.open("a+")
    try:
        fcntl.flock(lock_handle.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError as exc:
        lock_handle.close()
        raise RuntimeError("Another simulate instance holds the project lock. Refusing to start a second flight supervisor.") from exc

    run_id = _run_id()
    state_path = LOG_ROOT / "simulation_state.json"
    state = {
        "active": True,
        "pid": os.getpid(),
        "run_id": run_id,
        "started_utc": utc_now(),
        "world_selection": scene_selection if scene_selection in {"ma", "ma52"} else args.world,
        "ros_domain_id": project_config["ros_domain_id"],
        "gz_partition": project_config["gz_partition"],
    }
    processes: list[subprocess.Popen[Any]] = []
    nodes: list[FlightSupervisor] = []
    camera_nodes: list[CameraCompatibilityNode] = []
    executor: SingleThreadedExecutor | None = None
    ros_initialized = False
    state_written = False
    failure: str | None = None
    termination_signal: int | None = None
    previous_signal_handlers: dict[int, Any] = {}

    def request_orderly_shutdown(signum: int, _frame: Any) -> None:
        nonlocal termination_signal
        termination_signal = signum

    try:
        # Install SIGINT first and restore it last. Repeated Ctrl+C then only updates
        # the stop flag and cannot interrupt the resource cleanup below.
        for managed_signal in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            previous_signal_handlers[managed_signal] = signal.getsignal(managed_signal)
            signal.signal(managed_signal, request_orderly_shutdown)
        write_json_atomic(state_path, state)
        state_written = True
        with tempfile.TemporaryDirectory(prefix="uav-assignment-") as folder:
            launched_world = Path(folder) / "world.sdf"
            prepared_world = source_world
            scene_audit = None
            if scene_selection == "ma":
                from .ma_scene import prepare_ma_scene
                prepared_world, scene_audit = prepare_ma_scene(Path(folder), args.drones)
                write_json_atomic(LOG_ROOT / f"{run_id}_ma_preparation.json", scene_audit)
            elif scene_selection == "ma52":
                from .ma52_scene import prepare_ma52_scene
                prepared_world, scene_audit = prepare_ma52_scene(Path(folder), args.drones)
                write_json_atomic(LOG_ROOT / f"{run_id}_ma52_preparation.json", scene_audit)
            elif scene_selection == "generated":
                # Generated worlds don't need preparation; use directly
                prepared_world = source_world
                scene_audit = {"scene_type": "generated", "world_file": str(source_world)}
            make_world(model_path, args.drones, prepared_world).write(
                launched_world, encoding="unicode", xml_declaration=True
            )
            world_info = _world_information(scene_selection if scene_selection in {"ma", "ma52"} else args.world, source_world, launched_world)
            if scene_audit:
                world_info.update(seed=scene_audit.get("seed"), ma_preparation=scene_audit)
                shutil.copy2(launched_world, LOG_ROOT / f"{run_id}_{scene_selection}_launched.sdf")
            environment = os.environ.copy()
            # For headless operation, use Qt offscreen platform to avoid display requirement
            if args.no_gui:
                environment["QT_QPA_PLATFORM"] = "offscreen"
            if scene_audit and "resource_roots" in scene_audit:
                environment["GZ_SIM_RESOURCE_PATH"] = os.pathsep.join(scene_audit["resource_roots"] + [environment.get("GZ_SIM_RESOURCE_PATH", "")])
            gazebo_command = ["gz", "sim", "-r"]
            if args.no_gui:
                gazebo_command.append("-s")
            gazebo_command.append(str(launched_world))
            processes.append(
                subprocess.Popen(gazebo_command, env=environment, start_new_session=True)
            )
            processes.append(
                subprocess.Popen(
                    ["ros2", "run", "ros_gz_bridge", "parameter_bridge"]
                    + bridge_topics(args.drones),
                    env=environment,
                    start_new_session=True,
                )
            )
            # Keep the ROS context alive until our zero-command and owned-child cleanup finishes.
            rclpy.init(args=None, signal_handler_options=SignalHandlerOptions.NO)
            ros_initialized = True
            camera_contract = fixed_camera_information(model_path)
            executor = SingleThreadedExecutor()
            for index in range(args.drones):
                camera_node = CameraCompatibilityNode(
                    drone=index,
                    camera_pose_xyz_rpy=camera_contract["pose_xyz_rpy"],
                )
                camera_nodes.append(camera_node)
                executor.add_node(camera_node)
                node = FlightSupervisor(
                    drone=index,
                    run_id=run_id,
                    world_info=world_info,
                    horizontal_speed=args.horizontal_speed,
                    vertical_speed=args.vertical_speed,
                    yaw_rate=args.yaw_rate,
                    command_timeout=args.command_timeout,
                    mode_timeout=args.mode_timeout,
                    linear_acceleration=args.linear_acceleration,
                    yaw_acceleration=args.yaw_acceleration,
                )
                nodes.append(node)
                executor.add_node(node)
            print(
                f"Simulation started: run_id={run_id}, world={world_info['scene']}, "
                f"ROS_DOMAIN_ID={project_config['ros_domain_id']}, GZ_PARTITION={project_config['gz_partition']}",
                flush=True,
            )
            if scene_audit and "human_count" in scene_audit:
                print(f"Scene={scene_selection} source={source_world} SHA256={world_info['source_sha256']} "
                      f"loaded={launched_world} SHA256={world_info['launched_file_sha256']} "
                      f"figures={scene_audit['human_count']} furniture_includes={world_info['furniture_include_count']}", flush=True)
                if scene_selection == "ma52":
                    print(f"Generation manifest: seed={world_info['seed']} regions={scene_audit['regions']} "
                          f"furniture_and_objects={scene_audit['reported_furniture_and_objects']} "
                          f"decorations={scene_audit['reported_decorations']}", flush=True)
            elif scene_audit:
                print(f"Scene={scene_selection} source={source_world} SHA256={world_info['source_sha256']} "
                      f"loaded={launched_world} SHA256={world_info['launched_file_sha256']}", flush=True)
            print("Waiting for a stable origin and manual takeoff. Ctrl+C stops this simulation.", flush=True)
            while rclpy.ok() and termination_signal is None:
                executor.spin_once(timeout_sec=0.05)
                stopped = [process for process in processes if process.poll() is not None]
                if stopped:
                    failure = "Gazebo or the ROS–Gazebo bridge exited unexpectedly"
                    break
                fatal_faults = [node.fatal_error for node in nodes if node.fatal_error]
                if fatal_faults:
                    failure = fatal_faults[0]
                    break
            if termination_signal is not None:
                print(
                    f"Received {signal.Signals(termination_signal).name}. Clearing motion and stopping the simulation.",
                    flush=True,
                )
    except KeyboardInterrupt:
        termination_signal = termination_signal or signal.SIGINT
        print("Received Ctrl+C. Clearing motion and stopping the simulation.", flush=True)
    except Exception as exc:
        failure = f"{type(exc).__name__}: {exc}"
        raise
    finally:
        shutdown_results = []
        cleanup_errors: list[str] = []
        try:
            for node in nodes:
                try:
                    shutdown_results.append(node.prepare_shutdown())
                except Exception as exc:  # Child-process cleanup must still run if DDS is unhealthy.
                    cleanup_errors.append(f"prepare_shutdown: {exc!r}")
            if any(item["airborne"] for item in shutdown_results):
                try:
                    print(
                        "Warning: landing was not confirmed. This run is recorded as a simulation termination.",
                        flush=True,
                    )
                except Exception as exc:
                    cleanup_errors.append(f"airborne shutdown notice: {exc!r}")
            for node in nodes:
                if executor is not None:
                    try:
                        executor.remove_node(node)
                    except Exception as exc:
                        cleanup_errors.append(f"remove_node: {exc!r}")
                try:
                    node.destroy_node()
                except Exception as exc:
                    cleanup_errors.append(f"destroy_node: {exc!r}")
            for camera_node in camera_nodes:
                if executor is not None:
                    try:
                        executor.remove_node(camera_node)
                    except Exception as exc:
                        cleanup_errors.append(f"remove camera node: {exc!r}")
                try:
                    camera_node.destroy_node()
                except Exception as exc:
                    cleanup_errors.append(f"destroy camera node: {exc!r}")
            if ros_initialized:
                try:
                    rclpy.try_shutdown()
                except Exception as exc:
                    cleanup_errors.append(f"rclpy.try_shutdown: {exc!r}")
        finally:
            escaped = [d for process in processes for d in descendants(process.pid)]
            for process in reversed(processes):
                try:
                    _terminate_process_group(process)
                except Exception as exc:
                    cleanup_errors.append(f"process_cleanup: {exc!r}")
            try:
                forced = stop_escaped(escaped)
                if forced:
                    cleanup_errors.append(f"stopped escaped child processes: {forced}")
            except Exception as exc:
                cleanup_errors.append(f"escaped_process_cleanup: {exc!r}")
            state.update(
                {
                    "active": False,
                    "ended_utc": utc_now(),
                    "failure": failure,
                    "shutdown": shutdown_results,
                    "cleanup_errors": cleanup_errors,
                    "termination_signal": (
                        signal.Signals(termination_signal).name if termination_signal else None
                    ),
                }
            )
            try:
                if state_written:
                    write_json_atomic(state_path, state)
            finally:
                try:
                    for managed_signal, previous in reversed(
                        tuple(previous_signal_handlers.items())
                    ):
                        signal.signal(managed_signal, previous)
                finally:
                    fcntl.flock(lock_handle.fileno(), fcntl.LOCK_UN)
                    lock_handle.close()
    if failure:
        raise RuntimeError(failure)
    return 0

