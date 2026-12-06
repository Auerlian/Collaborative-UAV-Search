#!/usr/bin/env python3
"""Collaborative UAV manual flight and raw-image collection entry point."""

from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path
from shutil import which

from keybord_control.common import RAW_PHOTO_ROOT, apply_project_environment


def positive_float(value: str) -> float:
    number = float(value)
    if not math.isfinite(number) or number <= 0.0:
        raise argparse.ArgumentTypeError("Enter a finite value greater than zero")
    return number


def confidence_float(value: str) -> float:
    number = float(value)
    if not math.isfinite(number) or not 0 <= number <= 1:
        raise argparse.ArgumentTypeError("Confidence must be between 0 and 1")
    return number


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description=(
            "Fly with a fixed onboard camera and save original RGB frames. All commands use "
            "current_others/project_config.json to share the ROS domain, Gazebo partition and simulator."
        ),
        epilog=(
            "Start the full MA52 search with bash start_search.sh. For manual flight, use python3 main.py run --scene ma52 --drones 1 --detect. "
            "For separate processes, start simulate, keyboard, capture and optionally mouse. Focus the camera window. "
            "Press T to take off, WASD/RF to move, Q/E or right-drag to yaw, Space to save and L to land."
        ),
    )
    subparsers = parser.add_subparsers(dest="command", required=True)

    simulate = subparsers.add_parser(
        "simulate",
        help="Start the furnished world, ROS bridge and flight supervisor",
        description="Start the selected furnished world and wait for manual takeoff.",
    )
    simulate.add_argument("--drones", type=int, choices=(1, 3), default=1, help="Number of drones (default 1)")
    simulate.add_argument("--scene", choices=("legacy", "ma", "ma52", "generated"), default="legacy",
                          help="Choose the legacy world, MA 120-figure scene, MA52 52-figure scene, or generated world")
    simulate.add_argument(
        "--world",
        choices=("generated", "camera-positive", "camera-negative"),
        default="generated",
        help="Legacy world variant: generated, visible-target test or negative-view test (default generated)",
    )
    simulate.add_argument("--world-file", type=Path,
                          help="Generated SDF to launch; valid only with --scene generated")
    simulate.add_argument("--no-gui", action="store_true", help="Start only the Gazebo server for automated tests")
    simulate.add_argument(
        "--horizontal-speed", type=positive_float, default=0.25, help="Body-frame horizontal speed limit in m/s (default 0.25)"
    )
    simulate.add_argument(
        "--vertical-speed", type=positive_float, default=0.15, help="Body-frame vertical speed limit in m/s (default 0.15)"
    )
    simulate.add_argument(
        "--yaw-rate", type=positive_float, default=0.30, help="Body yaw rate limit in rad/s (default 0.30)"
    )
    simulate.add_argument(
        "--linear-acceleration", type=positive_float, default=0.60, help="Linear acceleration limit in m/s² (default 0.60)"
    )
    simulate.add_argument(
        "--yaw-acceleration", type=positive_float, default=0.90, help="Yaw acceleration limit in rad/s² (default 0.90)"
    )
    simulate.add_argument(
        "--command-timeout", type=positive_float, default=0.35, help="Camera-window input timeout in wall-clock seconds (default 0.35)"
    )
    simulate.add_argument(
        "--mode-timeout", type=positive_float, default=0.65, help="Keyboard/mouse heartbeat timeout in wall-clock seconds (default 0.65)"
    )

    keyboard = subparsers.add_parser(
        "keyboard",
        help="Enable manual keyboard flight input in the camera window",
        description="Send keyboard-mode heartbeats. Ctrl+C withdraws manual input and keeps airborne motors enabled.",
    )
    keyboard.add_argument("--drone", type=int, choices=(0, 1, 2), default=0, help="Drone ID (default 0)")

    capture = subparsers.add_parser(
        "capture",
        help="Open the operator camera window and press Space to save original frames",
        description=(
            "The camera window accepts keyboard and mouse input. Press Space to save a PNG from /drone_N/image without overlays."
        ),
    )
    capture.add_argument("--drone", type=int, choices=(0, 1, 2), default=0, help="Drone ID (default 0)")
    from keybord_control.yolo_detector import DEFAULT_WEIGHTS
    capture.add_argument("--detect", action="store_true", help="Enable live detection using the project YOLO weights")
    capture.add_argument("--weights", type=Path, default=DEFAULT_WEIGHTS, help="Path to custom detector weights")
    capture.add_argument("--conf", type=confidence_float, default=0.25, help="YOLO detection confidence threshold")
    capture.add_argument("--imgsz", type=int, choices=(320, 480, 640, 960, 1280), default=640)
    capture.add_argument("--device", choices=("auto", "cpu", "0"), default="auto")
    capture.add_argument("--detect-fps", type=positive_float, default=10.0, help="Maximum inference rate in Hz (latest frame only)")
    capture.add_argument("--integrated-mouse", action="store_true", help=argparse.SUPPRESS)
    capture.add_argument(
        "--output",
        type=Path,
        default=RAW_PHOTO_ROOT,
        help=f"Capture session root (default: {RAW_PHOTO_ROOT.name}/ under the project)",
    )
    capture.add_argument(
        "--image-max-age", type=positive_float, default=0.75, help="Maximum frame age for saving, in wall-clock seconds (default 0.75)"
    )
    capture.add_argument(
        "--pose-max-delta", type=positive_float, default=0.075, help="Maximum nearest-pose time difference in seconds (default 0.075)"
    )

    mouse = subparsers.add_parser(
        "mouse",
        help="Enable right-drag body yaw in the camera window",
        description=(
            "Send mouse-mode heartbeats. Ctrl+C exits mouse mode, clears mouse yaw and restores Q/E control."
        ),
    )
    mouse.add_argument("--drone", type=int, choices=(0, 1, 2), default=0, help="Drone ID (default 0)")
    run = subparsers.add_parser("run", help="Start the scene, single-drone controls and camera")
    run.add_argument("--scene", choices=("legacy", "ma", "ma52", "generated"), default="ma52")
    run.add_argument("--drones", type=int, choices=(1,), default=1)
    run.add_argument("--world-file", type=Path,
                     help="Generated SDF to launch and map; defaults to current_others/runtime_project/world.sdf")
    run.add_argument("--detect", action="store_true")
    run.add_argument("--search", action="store_true", help="Start room search planning, target mapping, RViz and the camera, then wait for manual takeoff")
    run.add_argument("--no-gui", action="store_true", help="Run without RViz, keyboard, or camera window (for automated tests)")
    run.add_argument("--weights", type=Path, default=DEFAULT_WEIGHTS)
    run.add_argument("--conf", type=confidence_float, default=0.25)
    run.add_argument("--imgsz", type=int, choices=(320, 480, 640, 960, 1280), default=640)
    run.add_argument("--device", choices=("auto", "cpu", "0"), default="auto")
    run.add_argument("--detect-fps", type=positive_float, default=10.0)
    return parser


def main(argv: list[str] | None = None) -> int:
    project_config = apply_project_environment()
    parser = build_parser()
    args = parser.parse_args(argv)
    try:
        if args.command in {"simulate", "run"} and (not which("ros2") or not which("gz")):
            raise RuntimeError("The simulator requires ros2 and gz. Source /opt/ros/jazzy/setup.bash or use run_ma52.sh.")
        if args.command == "simulate":
            from keybord_control.simulation import run_simulation

            return run_simulation(args, project_config)
        if args.command in {"keyboard", "mouse"}:
            from keybord_control.mode_client import run_mode

            return run_mode(args, args.command)
        if args.command == "capture":
            from keybord_control.capture_gui import run_capture

            return run_capture(args)
        if args.command == "run":
            from keybord_control.run_manager import run_all

            return run_all(args)
    except ModuleNotFoundError as exc:
        print(f"Missing Python module {exc.name}. Use the system Python and source /opt/ros/jazzy/setup.bash.", file=sys.stderr)
        return 2
    except (RuntimeError, ValueError, OSError) as exc:
        print(f"Error: {exc}", file=sys.stderr, flush=True)
        return 2
    parser.error(f"Unknown command:{args.command}")
    return 2


if __name__ == "__main__":
    raise SystemExit(main())

