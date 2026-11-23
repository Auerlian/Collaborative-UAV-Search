"""Launch the multi-drone SLAM stack using spawn frames from the exact SDF."""
import argparse
import math
import os
from pathlib import Path
import sys
import xml.etree.ElementTree as ET


def spawn_arguments(world_path: Path, count: int) -> list[str]:
    if count not in (1, 3):
        raise ValueError("drone count must be 1 or 3")
    world_path = world_path.expanduser().resolve()
    if not world_path.is_file():
        raise ValueError(f"generated world does not exist: {world_path}")
    world = ET.parse(world_path).getroot().find("world")
    if world is None or world.get("name") != "generated_world":
        raise ValueError("SLAM spawn extraction requires an Alex generated_world SDF")
    frames = {frame.get("name"): frame.findtext("pose") for frame in world.findall("frame")}
    result = []
    for index in range(count):
        name = f"drone_spawn_{index}"
        raw = frames.get(name)
        try:
            values = [float(item) for item in raw.split()] if raw else []
        except ValueError as error:
            raise ValueError(f"invalid pose for {name}") from error
        if len(values) != 6 or not all(math.isfinite(value) for value in values):
            raise ValueError(f"{name} must contain six finite SDF pose values")
        # The SLAM backend consumes x,y,z,yaw, while generated SDF frames store
        # x,y,z,roll,pitch,yaw.
        result.append(f"{values[0]:.9g},{values[1]:.9g},{values[2]:.9g},{values[5]:.9g}")
    return result


def launch_command(world_path: Path, count: int, height_fusion: bool = True,
                   map_scan_period: float | None = None) -> list[str]:
    spawns = spawn_arguments(world_path, count)
    drones = ",".join(f"drone{index + 1}" for index in range(count))
    command = ["ros2", "launch", "slam_backend", "multi_slam_stack.launch.py",
               f"auto_install_deps:=false", f"drones:={drones}", "rviz:=false",
               f"px4_height_fusion:={'true' if height_fusion else 'false'}"]
    command.extend(f"drone{index + 1}_spawn:={spawn}" for index, spawn in enumerate(spawns))
    if map_scan_period is not None:
        # Scans between keyframes for OctoMap (drone_frontend map_scan_period); 0 = keyframes only.
        command.append(f"map_scan_period:={map_scan_period:g}")
    return command


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--world", type=Path, required=True)
    parser.add_argument("--drones", type=int, choices=(1, 3), default=3)
    parser.add_argument("--px4-height-fusion", action="store_true")
    parser.add_argument("--map-scan-period", type=float, default=None,
                        help="seconds between map scans per drone (0 = keyframes only; default: the launch file's)")
    args = parser.parse_args(argv)
    try:
        command = launch_command(args.world, args.drones, args.px4_height_fusion, args.map_scan_period)
    except (OSError, ValueError, ET.ParseError) as error:
        parser.error(str(error))
    print("Launching generated-world SLAM: " + " ".join(command), flush=True)
    os.execvp(command[0], command)


if __name__ == "__main__":
    raise SystemExit(main())
