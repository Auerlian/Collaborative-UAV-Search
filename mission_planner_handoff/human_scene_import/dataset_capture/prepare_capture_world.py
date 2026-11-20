#!/usr/bin/env python3
"""Build an isolated ASCII-path capture world from the verified handoff."""

from __future__ import annotations

from pathlib import Path
from typing import Any
import argparse
import csv
import json
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET

from common import atomic_write_json, load_config, sha256_file, utc_now


LABEL_PLUGIN_FILENAME = "gz-sim-label-system"
LABEL_PLUGIN_NAME = "gz::sim::systems::Label"


def _sensor(
    link: ET.Element,
    *,
    name: str,
    sensor_type: str,
    topic: str,
    camera: dict[str, Any],
    mode_tag: tuple[str, str] | None = None,
) -> ET.Element:
    sensor = ET.SubElement(link, "sensor", {"name": name, "type": sensor_type})
    ET.SubElement(sensor, "pose").text = " ".join(
        str(value)
        for value in camera["body_to_sensor_xyz_m"] + camera["body_to_sensor_rpy_rad"]
    )
    ET.SubElement(sensor, "topic").text = topic
    camera_node = ET.SubElement(sensor, "camera")
    if mode_tag:
        ET.SubElement(camera_node, mode_tag[0]).text = mode_tag[1]
    ET.SubElement(camera_node, "horizontal_fov").text = str(camera["horizontal_fov_rad"])
    image = ET.SubElement(camera_node, "image")
    ET.SubElement(image, "width").text = str(camera["width"])
    ET.SubElement(image, "height").text = str(camera["height"])
    if sensor_type == "camera":
        ET.SubElement(image, "format").text = "R8G8B8"
    clip = ET.SubElement(camera_node, "clip")
    ET.SubElement(clip, "near").text = str(camera["near_clip_m"])
    ET.SubElement(clip, "far").text = str(camera["far_clip_m"])
    ET.SubElement(camera_node, "triggered").text = "true"
    ET.SubElement(camera_node, "trigger_topic").text = camera["topics"]["trigger"]
    ET.SubElement(sensor, "always_on").text = "true"
    ET.SubElement(sensor, "update_rate").text = str(camera["update_rate_hz"])
    ET.SubElement(sensor, "visualize").text = "false"
    return sensor


def add_camera_rig(world: ET.Element, config: dict[str, Any]) -> None:
    camera = config["camera"]
    geometry = config["uav_geometry"]
    if any(model.get("name") == camera["rig_model_name"] for model in world.findall("model")):
        raise ValueError(f"World already contains {camera['rig_model_name']}")

    model = ET.SubElement(world, "model", {"name": camera["rig_model_name"]})
    ET.SubElement(model, "static").text = "true"
    home = camera["home_body_pose"]
    ET.SubElement(model, "pose").text = f"{home[0]} {home[1]} {home[2]} 0 0 {home[3]}"
    link = ET.SubElement(model, "link", {"name": camera["rig_link_name"]})
    collision = ET.SubElement(link, "collision", {"name": "uav_body_collision"})
    collision_geometry = ET.SubElement(collision, "geometry")
    box = ET.SubElement(collision_geometry, "box")
    ET.SubElement(box, "size").text = " ".join(
        str(value) for value in geometry["collision_box_size_m"]
    )

    topics = camera["topics"]
    _sensor(
        link,
        name=camera["rgb_sensor_name"],
        sensor_type="camera",
        topic=topics["rgb"],
        camera=camera,
    )
    _sensor(
        link,
        name=camera["instance_sensor_name"],
        sensor_type="segmentation",
        topic=topics["instance_base"],
        camera=camera,
        mode_tag=("segmentation_type", "instance"),
    )
    _sensor(
        link,
        name=camera["visible_box_sensor_name"],
        sensor_type="boundingbox_camera",
        topic=topics["visible_boxes"],
        camera=camera,
        mode_tag=("box_type", "visible_2d"),
    )
    _sensor(
        link,
        name=camera["full_box_sensor_name"],
        sensor_type="boundingbox_camera",
        topic=topics["full_boxes"],
        camera=camera,
        mode_tag=("box_type", "full_2d"),
    )


def label_humans(world: ET.Element, coordinates: Path) -> list[dict[str, Any]]:
    with coordinates.open(encoding="utf-8-sig", newline="") as handle:
        rows = list(csv.DictReader(handle))
    if len(rows) != 120 or len({row["human_id"] for row in rows}) != 120:
        raise ValueError("Expected 120 unique human IDs in live_centres.csv")
    models = {
        model.get("name"): model
        for model in world.findall("model")
        if (model.get("name") or "").startswith("human_")
    }
    if set(models) != {row["human_id"] for row in rows}:
        raise ValueError("Human IDs in the world and coordinate CSV differ")

    mapping: list[dict[str, Any]] = []
    for label_id, row in enumerate(sorted(rows, key=lambda item: item["human_id"]), start=1):
        if label_id > 120:
            raise ValueError("Label allocation exceeded the audited 1..120 range")
        model = models[row["human_id"]]
        if any(plugin.get("name") == LABEL_PLUGIN_NAME for plugin in model.findall("plugin")):
            raise ValueError(f"Duplicate Label plugin on {row['human_id']}")
        plugin = ET.SubElement(
            model,
            "plugin",
            {"filename": LABEL_PLUGIN_FILENAME, "name": LABEL_PLUGIN_NAME},
        )
        ET.SubElement(plugin, "label").text = str(label_id)
        mapping.append(
            {
                "label_id": label_id,
                "human_id": row["human_id"],
                "target_uid": row["target_uid"],
                "room": row["room"],
                "pose_type": row["pose_type"],
                "support": row["support"],
            }
        )
    return mapping


def staticize_runtime_furniture(runtime_models: Path) -> list[str]:
    changed: list[str] = []
    for model_sdf in sorted(runtime_models.glob("ma_furniture_*/model.sdf")):
        tree = ET.parse(model_sdf)
        model = tree.getroot().find("model")
        if model is None:
            raise ValueError(f"No model element in {model_sdf}")
        static = model.find("static")
        if static is None:
            static = ET.Element("static")
            model.insert(0, static)
        if (static.text or "").strip().lower() != "true":
            static.text = "true"
            changed.append(model_sdf.parent.name)
        ET.indent(tree, space="  ")
        tree.write(model_sdf, encoding="utf-8", xml_declaration=True)
    return changed


def prepare(config_path: Path, runtime_root: Path) -> dict[str, Any]:
    config = load_config(config_path)
    scene_root = Path(config["paths"]["scene_root"]).resolve()
    source_world = Path(config["paths"]["source_world"]).resolve()
    coordinates = Path(config["paths"]["coordinates_csv"]).resolve()
    if runtime_root.exists() and any(runtime_root.iterdir()):
        raise ValueError(f"Runtime root must be empty: {runtime_root}")
    runtime_root.mkdir(parents=True, exist_ok=True)
    package_copy = runtime_root / "package"
    shutil.copytree(scene_root, package_copy, symlinks=False)
    shutil.rmtree(package_copy / ".runtime", ignore_errors=True)

    prepare_result = subprocess.run(
        [sys.executable, str(package_copy / "launch.py"), "--prepare-only"],
        cwd=package_copy,
        check=True,
        text=True,
        capture_output=True,
    )
    if "PACKAGE FILE CHECK PASS: 465 files" not in prepare_result.stdout:
        raise RuntimeError("The copied package did not pass its 465-file verification")

    prepared_world = package_copy / ".runtime" / "world_120.sdf"
    tree = ET.parse(prepared_world)
    world = tree.getroot().find("world")
    if world is None or world.get("name") != config["world"]["name"]:
        raise ValueError("Prepared world name does not match configuration")
    id_map = label_humans(world, coordinates)
    add_camera_rig(world, config)
    staticized = staticize_runtime_furniture(package_copy / ".runtime" / "models")
    staticized_set = set(staticized)
    staticized_instances = [
        include.findtext("name", default="")
        for include in world.findall("include")
        if Path(include.findtext("uri", default="")).name in staticized_set
    ]

    derived_world = runtime_root / "capture_world.sdf"
    ET.indent(tree, space="  ")
    tree.write(derived_world, encoding="utf-8", xml_declaration=True)
    derived_hash = sha256_file(derived_world)
    source_hash = sha256_file(source_world)
    manifest = {
        "created_utc": utc_now(),
        "source_scene_root": str(scene_root),
        "source_world": str(source_world),
        "source_world_sha256": source_hash,
        "derived_world": str(derived_world),
        "derived_world_sha256": derived_hash,
        "package_verification": "PASS_465_FILES",
        "human_label_count": len(id_map),
        "label_range": [1, 120],
        "background_label": 0,
        "camera_rig_added": config["camera"]["rig_model_name"],
        "furniture_staticized_in_runtime_copy": staticized,
        "furniture_staticized_count": len(staticized),
        "furniture_instances_staticized_in_runtime_copy": staticized_instances,
        "furniture_instances_staticized_count": len(staticized_instances),
        "source_files_modified": False,
        "prepare_stdout": prepare_result.stdout.strip().splitlines(),
    }
    atomic_write_json(runtime_root / "world_derivation.json", manifest)
    atomic_write_json(runtime_root / "id_map.json", id_map)
    return {**manifest, "id_map": id_map}


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=Path(__file__).with_name("config.yaml"))
    parser.add_argument("--runtime-root", type=Path, required=True)
    parser.add_argument("--print-json", action="store_true")
    args = parser.parse_args()
    result = prepare(args.config.resolve(), args.runtime_root.resolve())
    if args.print_json:
        print(json.dumps({key: value for key, value in result.items() if key != "id_map"}, indent=2))
    else:
        print(f"DERIVED CAPTURE WORLD PASS: {result['derived_world']}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
