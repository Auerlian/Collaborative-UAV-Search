"""Prepare the supplied MA scene in a temporary ASCII path, preserving its source."""

from __future__ import annotations

import hashlib
import json
import math
from pathlib import Path
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET

import yaml

from .common import PROJECT_ROOT, RUNTIME_ROOT

SCENE_ROOT = PROJECT_ROOT / "MA_HumanScene_2026-11-13"
SCENE_WORLD = SCENE_ROOT / "worlds/world_120.sdf"


def prepare_ma_scene(folder: Path, drones: int) -> tuple[Path, dict]:
    """Use the package's resource resolver on a verified copy; audit the takeoff shaft."""
    if drones != 1:
        raise ValueError("Only the single-drone spawn is verified for MA. Use --drones 1.")
    checksum_path = SCENE_ROOT / "checksums.json"
    checksums = json.loads(checksum_path.read_text(encoding="utf-8"))
    for relative, expected in checksums.items():
        source = (SCENE_ROOT / relative).resolve()
        if not source.is_relative_to(SCENE_ROOT.resolve()) or not source.is_file():
            raise ValueError(f"Missing MA asset or path outside the scene directory: {relative}")
        if hashlib.sha256(source.read_bytes()).hexdigest() != expected:
            raise ValueError(f"MA scene file checksum mismatch: {relative}")
    # Gazebo 8 fails to resolve some material paths containing non-ASCII text.
    # Copy all supplied resources, not just the world SDF.
    shadow = folder / "ma_scene"
    shutil.copytree(SCENE_ROOT, shadow, ignore=shutil.ignore_patterns(".runtime", "__pycache__"))
    result = subprocess.run([sys.executable, str(shadow / "launch.py"), "--prepare-only"],
                            text=True, capture_output=True, check=True)
    print(result.stdout.strip(), flush=True)
    world_path = shadow / ".runtime/world_120.sdf"
    tree = ET.parse(world_path)
    world = tree.getroot().find("world")
    if world is None:
        raise ValueError("The MA SDF has no world element")
    names = [x.get("name", "") for x in world.findall("model")]
    names += [x.findtext("name", "") for x in world.findall("include")]
    if any(name.startswith("drone_") for name in names):
        raise ValueError("The MA scene already contains a drone. Refusing a duplicate spawn.")

    # Reuse existing conservative UAV-volume geometry checks, with the NEW source paths.
    from human_scene_import.dataset_capture.camera_pose_sampler import CameraPoseSampler
    config = yaml.safe_load((PROJECT_ROOT / "human_scene_import/dataset_capture/config.yaml").read_text())
    config["paths"].update(scene_root=str(shadow), source_world=str(shadow / "worlds/world_120.sdf"),
                           layout_json=str(shadow / "docs/full_layout_120.json"),
                           coordinates_csv=str(shadow / "coordinates/live_centres.csv"),
                           uav_sdf=str(RUNTIME_ROOT / "drone.sdf"))
    config["uav_geometry"]["horizontal_safety_margin_m"] = 0.15
    config_path = folder / "spawn_geometry.yaml"
    config_path.write_text(yaml.safe_dump(config), encoding="utf-8")
    sampler = CameraPoseSampler(config_path, world_path=world_path)
    target = sampler.human_by_id["human_r05_002"]
    # Open floor in room_5, derived from the supplied target position, not legacy spawns.
    x = target.centre[0] + 1.5 / math.sqrt(2)
    y = target.centre[1] + 1.5 / math.sqrt(2)
    yaw = -3 * math.pi / 4
    for heading in [i * math.pi / 4 for i in range(8)]:
        collisions = sampler._vertical_shaft_collisions(
            x, y, heading, 0.06, 1.45, ignore_floor=True, enforce_z_policy=False)
        if collisions:
            raise ValueError(f"Obstructed MA spawn or takeoff column:{collisions}")
    spawn = world.find("frame[@name='drone_spawn_0']")
    if spawn is None:
        spawn = ET.SubElement(world, "frame", name="drone_spawn_0")
    pose = spawn.find("pose")
    if pose is None:
        pose = ET.SubElement(spawn, "pose")
    original_spawn = pose.text
    pose.text = f"{x:.12f} {y:.12f} 0.06 0 0 {yaw:.12f}"
    tree.write(world_path, encoding="unicode", xml_declaration=True)
    human_sizes = [[h.bounds.upper[i] - h.bounds.lower[i] for i in range(3)] for h in sampler.humans]
    report = {
        "scene_package": str(SCENE_ROOT), "source_world": str(SCENE_WORLD),
        "world_name": world.get("name"), "verified_package_files": len(checksums),
        "sdf_version": tree.getroot().get("version"), "rooms": sorted({h.room for h in sampler.humans}),
        "furniture_count": len(world.findall("include")), "human_count": len(sampler.humans),
        "human_ids": [h.human_id for h in sampler.humans],
        "human_pose_types": sorted({h.pose_type for h in sampler.humans}),
        "human_world_aabb_size_min_xyz_m": [min(s[i] for s in human_sizes) for i in range(3)],
        "human_world_aabb_size_max_xyz_m": [max(s[i] for s in human_sizes) for i in range(3)],
        "source_has_drone": False, "original_spawn_0": original_spawn,
        "validated_spawn_xyz_rpy": [x, y, 0.06, 0.0, 0.0, yaw],
        "spawn_room": "room_5", "observation_reference_human": target.human_id,
        "takeoff_clearance": {"body_collision_size_m": list(sampler.body_size),
                              "horizontal_margin_m": 0.15, "vertical_margin_m": 0.03,
                              "shaft_body_z_m": [0.06, 1.45], "yaw_samples": 8,
                              "obstacle_count": len(sampler.obstacles), "collisions": [],
                              "floor_ignored_only_for_takeoff": True,
                              "scope": "local geometric takeoff check; not whole-house flight certification"},
        "runtime_shadow": str(shadow), "resource_roots": [str(shadow / "models"), str(shadow / ".runtime/models")],
        "people_and_furniture_poses_changed": False,
    }
    return world_path, report
