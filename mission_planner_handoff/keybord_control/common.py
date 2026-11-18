"""Shared paths, project identity, topic names, and small I/O helpers."""

from __future__ import annotations

import hashlib
import json
import os
from datetime import datetime, timezone
from pathlib import Path
from typing import Any


PROJECT_ROOT = Path(__file__).resolve().parents[1]
RUNTIME_ROOT = PROJECT_ROOT / "current_others" / "runtime_project"
RAW_PHOTO_ROOT = PROJECT_ROOT / "raw_photo"
LOG_ROOT = PROJECT_ROOT / "current_others" / "logs"
CONFIG_PATH = PROJECT_ROOT / "current_others" / "project_config.json"

DEFAULT_CONFIG = {
    "ros_domain_id": 73,
    "gz_partition": "collaborative_uav_assignment",
    "pose_source": "gazebo_ground_truth",
    "collection_mode": "manual_collection",
}


def load_project_config() -> dict[str, Any]:
    """Load the small checked-in configuration and validate shared identifiers."""
    config = DEFAULT_CONFIG.copy()
    if CONFIG_PATH.exists():
        loaded = json.loads(CONFIG_PATH.read_text(encoding="utf-8"))
        if not isinstance(loaded, dict):
            raise ValueError(f"Configuration must be a JSON object: {CONFIG_PATH}")
        config.update(loaded)
    domain = int(config["ros_domain_id"])
    if not 0 <= domain <= 232:
        raise ValueError("ros_domain_id must be between 0 and 232")
    partition = str(config["gz_partition"]).strip()
    if not partition:
        raise ValueError("gz_partition cannot be empty")
    config["ros_domain_id"] = domain
    config["gz_partition"] = partition
    return config


def apply_project_environment() -> dict[str, Any]:
    """Apply one ROS domain and Gazebo partition to every command."""
    config = load_project_config()
    os.environ["ROS_DOMAIN_ID"] = str(config["ros_domain_id"])
    os.environ["GZ_PARTITION"] = str(config["gz_partition"])
    return config


def control_topic(drone: int, suffix: str) -> str:
    return f"/manual_control/drone_{drone}/{suffix}"


def utc_now() -> str:
    return datetime.now(timezone.utc).isoformat(timespec="microseconds").replace("+00:00", "Z")


def stamp_to_ns(stamp: Any) -> int:
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def write_json_atomic(path: Path, value: Any) -> None:
    """Write JSON through a same-directory temporary file."""
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(f".{path.name}.{os.getpid()}.tmp")
    temporary.write_text(
        json.dumps(value, ensure_ascii=False, indent=2, sort_keys=True) + "\n",
        encoding="utf-8",
    )
    os.replace(temporary, path)

