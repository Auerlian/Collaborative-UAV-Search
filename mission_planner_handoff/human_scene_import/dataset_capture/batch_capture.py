#!/usr/bin/env python3
"""Durable Gazebo batch capture for the formal 2,500-image YOLO dataset.

The batch controller deliberately keeps accepted artifacts in a commit journal
under ``.capture`` until the batch finalizer assigns the room-grouped split.
Each accepted sample is written atomically and the manifest is appended last,
so an interrupted run can quarantine incomplete artifacts and resume without
overwriting a valid sample.
"""

from __future__ import annotations

from collections import Counter, defaultdict
from dataclasses import asdict
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Iterable
import csv
import fcntl
import hashlib
import json
import math
import os
import re
import shutil
import tempfile
import uuid

import numpy as np
from PIL import Image as PillowImage

try:
    from annotation_exporter import (
        AnnotationFrame,
        AnnotationPolicy,
        build_frame_annotations,
        decode_gazebo_rgb,
        decode_labeled_boxes,
        decode_semantic_label_map,
        write_bytes_exclusive_atomic,
        write_label_map_png_exclusive,
        write_yolo_labels_exclusive,
    )
    from batch_sampler import BatchCandidateGenerator
    from capture import (
        REQUIRED_STREAMS,
        CaptureError,
        GazeboCaptureSession,
        _annotation_people,
        _camera_contract,
        _camera_info_dict,
        _candidate_body_pose,
        _draw_overlay,
        _geometry_from_candidate,
        _header_data,
        _partial_geometry_evidence,
        _png_bytes,
        _quaternion_from_yaw,
        _relative,
        _sha256_bytes,
        _stamp,
        _stamp_dict,
        _target_human_id,
        goal_matches,
        load_truth,
        sensor_pose_from_body,
    )
    from common import (
        append_jsonl_fsync,
        atomic_write_bytes,
        atomic_write_json,
        atomic_write_text,
        load_config,
        sha256_file,
        utc_now,
    )
    from prepare_capture_world import prepare
except ImportError:  # pragma: no cover - package-style use
    from .annotation_exporter import (
        AnnotationFrame,
        AnnotationPolicy,
        build_frame_annotations,
        decode_gazebo_rgb,
        decode_labeled_boxes,
        decode_semantic_label_map,
        write_bytes_exclusive_atomic,
        write_label_map_png_exclusive,
        write_yolo_labels_exclusive,
    )
    from .batch_sampler import BatchCandidateGenerator
    from .capture import (
        REQUIRED_STREAMS,
        CaptureError,
        GazeboCaptureSession,
        _annotation_people,
        _camera_contract,
        _camera_info_dict,
        _candidate_body_pose,
        _draw_overlay,
        _geometry_from_candidate,
        _header_data,
        _partial_geometry_evidence,
        _png_bytes,
        _quaternion_from_yaw,
        _relative,
        _sha256_bytes,
        _stamp,
        _stamp_dict,
        _target_human_id,
        goal_matches,
        load_truth,
        sensor_pose_from_body,
    )
    from .common import (
        append_jsonl_fsync,
        atomic_write_bytes,
        atomic_write_json,
        atomic_write_text,
        load_config,
        sha256_file,
        utc_now,
    )
    from .prepare_capture_world import prepare


FORMAL_COUNT = 2500
POSE_TYPES = (
    "standing_raised",
    "seated",
    "squatting",
    "lying_back",
    "lying_side",
    "lying_diagonal",
)
VIEW_SECTORS = ("front", "rear", "left", "right", "front_left_oblique")
PRIMARY_GOALS = (
    "clear_single_person",
    "multiple_people",
    "partially_occluded",
    "small_target",
    "negative",
    "fully_occluded",
)

# Exact 8/2/2 room-grouped distribution agreed for the formal batch.
FORMAL_SPLIT_GOAL_QUOTAS: dict[str, dict[str, int]] = {
    "train": {
        "clear_single_person": 566,
        "multiple_people": 300,
        "partially_occluded": 233,
        "small_target": 233,
        "negative": 200,
        "fully_occluded": 134,
    },
    "val": {
        "clear_single_person": 142,
        "multiple_people": 75,
        "partially_occluded": 58,
        "small_target": 59,
        "negative": 50,
        "fully_occluded": 33,
    },
    "test": {
        "clear_single_person": 142,
        "multiple_people": 75,
        "partially_occluded": 59,
        "small_target": 58,
        "negative": 50,
        "fully_occluded": 33,
    },
}

# The first thirty are a representative gate in the same final run.
GATE_SPLIT_GOAL_QUOTAS: dict[str, dict[str, int]] = {
    "train": {
        "clear_single_person": 6,
        "multiple_people": 3,
        "partially_occluded": 3,
        "small_target": 3,
        "negative": 3,
        "fully_occluded": 2,
    },
    "val": {
        "clear_single_person": 2,
        "multiple_people": 1,
        "partially_occluded": 0,
        "small_target": 1,
        "negative": 0,
        "fully_occluded": 1,
    },
    "test": {
        "clear_single_person": 2,
        "multiple_people": 1,
        "partially_occluded": 1,
        "small_target": 0,
        "negative": 1,
        "fully_occluded": 0,
    },
}


def _normalise_angle(value: float) -> float:
    return math.atan2(math.sin(value), math.cos(value))


def _height_bin(height: float) -> str:
    if height < 10.0:
        return "<10"
    if height < 20.0:
        return "10-20"
    if height < 40.0:
        return "20-40"
    if height < 80.0:
        return "40-80"
    return ">=80"


def _tree_sha256(root: Path) -> str:
    digest = hashlib.sha256()
    if not root.exists():
        return "MISSING"
    for path in sorted(item for item in root.rglob("*") if item.is_file()):
        digest.update(path.relative_to(root).as_posix().encode("utf-8"))
        digest.update(b"\0")
        digest.update(sha256_file(path).encode("ascii"))
        digest.update(b"\n")
    return digest.hexdigest()


def _protected_hashes(config: dict[str, Any], output_root: Path) -> dict[str, str]:
    values = {
        "source_world": Path(config["paths"]["source_world"]),
        "coordinates_csv": Path(config["paths"]["coordinates_csv"]),
        "layout_json": Path(config["paths"]["layout_json"]),
        "uav_sdf": Path(config["paths"]["uav_sdf"]),
    }
    result = {name: sha256_file(path.resolve()) for name, path in values.items()}
    pilots = sorted(path for path in output_root.glob("pilot_*") if path.is_dir())
    result["pilot_tree"] = _tree_sha256(pilots[-1]) if pilots else "MISSING"
    result["pilot_path"] = str(pilots[-1]) if pilots else "MISSING"
    return result


def _disk_evidence(path: Path, minimum: int) -> dict[str, Any]:
    usage = shutil.disk_usage(path)
    evidence = {
        "checked_utc": utc_now(),
        "path": str(path.resolve()),
        "total_bytes": usage.total,
        "used_bytes": usage.used,
        "free_bytes": usage.free,
        "minimum_required_free_bytes": minimum,
        "pass": usage.free >= minimum,
    }
    if not evidence["pass"]:
        raise CaptureError(
            f"Insufficient disk space: {usage.free} bytes free, {minimum} required"
        )
    return evidence


def _smooth_order(counts: dict[tuple[str, str], int]) -> list[tuple[str, str]]:
    """Deterministically interleave quota keys without long category runs."""

    remaining = dict(counts)
    total = sum(remaining.values())
    if total <= 0:
        return []
    weights = dict(remaining)
    scores = {key: 0 for key in remaining}
    result: list[tuple[str, str]] = []
    keys = sorted(remaining)
    while len(result) < total:
        for key in keys:
            if remaining[key] > 0:
                scores[key] += weights[key]
        available = [key for key in keys if remaining[key] > 0]
        selected = max(available, key=lambda key: (scores[key], key))
        scores[selected] -= total
        remaining[selected] -= 1
        result.append(selected)
    return result


def build_requirement_schedule(count: int) -> list[dict[str, Any]]:
    if count < 1 or count > FORMAL_COUNT:
        raise CaptureError(f"Batch count must be in 1..{FORMAL_COUNT}, got {count}")
    gate_counts = {
        (split, goal): value
        for split, goals in GATE_SPLIT_GOAL_QUOTAS.items()
        for goal, value in goals.items()
    }
    formal_counts = {
        (split, goal): value
        for split, goals in FORMAL_SPLIT_GOAL_QUOTAS.items()
        for goal, value in goals.items()
    }
    if sum(gate_counts.values()) != 30 or sum(formal_counts.values()) != FORMAL_COUNT:
        raise AssertionError("Internal batch quotas do not sum to 30 and 2500")
    remaining = {key: formal_counts[key] - gate_counts.get(key, 0) for key in formal_counts}
    if any(value < 0 for value in remaining.values()):
        raise AssertionError("Gate quota exceeds formal quota")
    order = _smooth_order(gate_counts) + _smooth_order(remaining)
    goal_ordinals: Counter[str] = Counter()
    split_goal_ordinals: Counter[tuple[str, str]] = Counter()
    schedule: list[dict[str, Any]] = []
    for index, (split, goal) in enumerate(order, start=1):
        ordinal = goal_ordinals[goal]
        split_ordinal = split_goal_ordinals[(split, goal)]
        goal_ordinals[goal] += 1
        split_goal_ordinals[(split, goal)] += 1
        requirement = {
            "requirement_id": f"r{index:06d}",
            "sample_index": index,
            "primary_goal": goal,
            "split": split,
            "goal_ordinal": ordinal,
            "split_goal_ordinal": split_ordinal,
            "trajectory_id": f"{split}_{goal}_{split_ordinal // 5:04d}",
        }
        if goal == "clear_single_person":
            requirement["pose_type"] = POSE_TYPES[ordinal % len(POSE_TYPES)]
            requirement["view_sector"] = VIEW_SECTORS[ordinal % len(VIEW_SECTORS)]
        elif goal == "small_target":
            # Low-profile poses reach the authoritative 10--40 px band inside
            # the finite rooms without pretending that a preset distance is a
            # small target.  The balanced clear-single quota already enforces
            # strong coverage of all six poses.
            small_poses = ("lying_back", "lying_side", "lying_diagonal", "squatting", "seated")
            requirement["pose_type"] = small_poses[ordinal % len(small_poses)]
        elif goal == "partially_occluded":
            requirement["pose_type"] = POSE_TYPES[ordinal % len(POSE_TYPES)]
        schedule.append(requirement)
    return schedule[:count]


def _read_jsonl(path: Path) -> list[dict[str, Any]]:
    if not path.exists():
        return []
    result: list[dict[str, Any]] = []
    with path.open(encoding="utf-8") as handle:
        for line_number, line in enumerate(handle, start=1):
            if not line.strip():
                continue
            try:
                row = json.loads(line)
            except json.JSONDecodeError as error:
                raise CaptureError(f"Invalid JSONL at {path}:{line_number}: {error}") from error
            if not isinstance(row, dict):
                raise CaptureError(f"Non-object JSONL row at {path}:{line_number}")
            result.append(row)
    return result


def _read_manifest_with_tail_recovery(path: Path, state_dir: Path) -> list[dict[str, Any]]:
    """Recover only a torn final JSONL write; corruption elsewhere is fatal."""

    payload = path.read_bytes()
    if not payload or payload.endswith((b"\n", b"\r")):
        return _read_jsonl(path)
    lines = payload.splitlines(keepends=True)
    prefix = b"".join(lines[:-1])
    # Every complete prefix row must still be valid.  This deliberately
    # refuses to hide corruption anywhere except the non-newline tail.
    temporary_prefix = state_dir / ".manifest_prefix_validation.jsonl"
    atomic_write_bytes(temporary_prefix, prefix)
    try:
        records = _read_jsonl(temporary_prefix)
    finally:
        temporary_prefix.unlink(missing_ok=True)
    tail = lines[-1]
    try:
        value = json.loads(tail.decode("utf-8"))
        if not isinstance(value, dict):
            raise ValueError("final JSONL value is not an object")
    except (UnicodeError, json.JSONDecodeError, ValueError):
        evidence = state_dir / (
            "manifest_torn_tail_"
            + datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S_%fZ")
            + ".bin"
        )
        atomic_write_bytes(evidence, tail)
        atomic_write_bytes(path, prefix)
        append_jsonl_fsync(state_dir / "recovery_events.jsonl", {
            "utc": utc_now(),
            "event": "quarantined_torn_manifest_tail",
            "tail_evidence": str(evidence.relative_to(state_dir.parent)),
            "preserved_record_count": len(records),
        })
        return records
    # A complete JSON object missing only its final newline is a committed
    # row. Normalize the delimiter before any subsequent append.
    atomic_write_bytes(path, payload + b"\n")
    records.append(value)
    append_jsonl_fsync(state_dir / "recovery_events.jsonl", {
        "utc": utc_now(),
        "event": "restored_missing_manifest_newline",
        "preserved_record_count": len(records),
    })
    return records


def _dhash(rgb: np.ndarray) -> str:
    image = PillowImage.fromarray(rgb, mode="RGB").convert("L").resize(
        (9, 8), resample=PillowImage.Resampling.BILINEAR
    )
    values = np.asarray(image, dtype=np.uint8)
    bits = values[:, 1:] > values[:, :-1]
    number = 0
    for bit in bits.reshape(-1):
        number = (number << 1) | int(bit)
    return f"{number:016x}"


def _hamming_hex(first: str, second: str) -> int:
    return (int(first, 16) ^ int(second, 16)).bit_count()


def _pixel_sha(rgb: np.ndarray) -> str:
    return hashlib.sha256(memoryview(np.ascontiguousarray(rgb))).hexdigest()


def _write_id_map(path: Path, rows: list[dict[str, Any]]) -> None:
    if path.exists():
        return
    with path.open("x", encoding="utf-8", newline="") as handle:
        writer = csv.DictWriter(
            handle,
            fieldnames=["label_id", "human_id", "target_uid", "room", "pose_type", "support"],
        )
        writer.writeheader()
        writer.writerows(rows)
        handle.flush()
        os.fsync(handle.fileno())


def _validate_camera_info(config: dict[str, Any], streams: dict[str, Any]) -> dict[str, dict[str, Any]]:
    expected_k = [float(value) for value in config["batch"]["active_K"]]
    expected_d = [float(value) for value in config["batch"]["distortion"]]
    result = {
        key: _camera_info_dict(streams[key])
        for key in ("rgb_info", "instance_info", "visible_info", "full_info")
    }
    rgb = result["rgb_info"]
    if rgb["width"] != int(config["camera"]["width"]) or rgb["height"] != int(config["camera"]["height"]):
        raise CaptureError(f"RGB CameraInfo resolution mismatch: {rgb['width']}x{rgb['height']}")
    if len(rgb["K"]) != 9 or any(abs(a - b) > 1e-3 for a, b in zip(rgb["K"], expected_k)):
        raise CaptureError(f"RGB CameraInfo K differs from active contract: {rgb['K']} vs {expected_k}")
    if len(rgb["D"]) != len(expected_d) or any(abs(a - b) > 1e-9 for a, b in zip(rgb["D"], expected_d)):
        raise CaptureError(f"RGB CameraInfo D differs from active contract: {rgb['D']} vs {expected_d}")
    return result


def _goal_for_candidate(primary: str, requirement: dict[str, Any], candidate: dict[str, Any]) -> dict[str, Any]:
    kind = {
        "clear_single_person": "pose",
        "small_target": "pose",
        "multiple_people": "multi",
        "partially_occluded": "partial_occlusion",
        "negative": "negative",
        "fully_occluded": "fully_occluded",
    }[primary]
    goal: dict[str, Any] = {
        "name": primary,
        "kind": kind,
        "pose_type": requirement.get("pose_type"),
    }
    if kind == "multi":
        goal["minimum_visible_humans"] = 2
    target = _target_human_id(goal, candidate)
    if target:
        goal["target_human_id"] = target
    return goal


def _bbox_stats(detections: list[dict[str, Any]]) -> list[dict[str, Any]]:
    result: list[dict[str, Any]] = []
    for detection in detections:
        left, top, right, bottom = (
            float(value) for value in detection["bbox_xyxy_exclusive_px"]
        )
        width, height = right - left, bottom - top
        stats = {
            "width_px": width,
            "height_px": height,
            "area_px2": width * height,
            "visible_pixels": int(detection["visible_pixels"]),
            "height_bin": _height_bin(height),
        }
        detection["bbox_stats"] = stats
        result.append({"human_id": detection["human_id"], **stats})
    return result


def _render_acceptance(
    primary: str,
    requirement: dict[str, Any],
    candidate: dict[str, Any],
    annotations: AnnotationFrame,
    detections: list[dict[str, Any]],
    truth: dict[int, dict[str, Any]],
    room_split: dict[str, str],
    config: dict[str, Any],
) -> tuple[bool, str, list[str], dict[str, Any]]:
    visible = set(int(value) for value in annotations.visible_label_ids)
    exported = set(int(value) for value in annotations.exported_label_ids)
    if not annotations.valid:
        return False, f"annotation errors: {list(annotations.errors)}", [], {}
    if visible != exported:
        return False, f"visible labels without reliable YOLO boxes: visible={sorted(visible)}, exported={sorted(exported)}", [], {}
    minimum_height = float(config["batch"]["bbox_minimum_height_px"])
    stats = _bbox_stats(detections)
    too_small = [row for row in stats if row["height_px"] < minimum_height]
    if too_small:
        return False, f"formal detection below {minimum_height:g}px: {too_small}", [], {"bbox_stats": stats}

    goal = _goal_for_candidate(primary, requirement, candidate)
    target_id = _target_human_id(goal, candidate)
    target_detection = next((row for row in detections if row["human_id"] == target_id), None)
    detected_rooms = sorted({str(row["room"]) for row in detections})
    mapped_splits = {room_split.get(room) for room in detected_rooms}
    if None in mapped_splits or any(value != requirement["split"] for value in mapped_splits):
        return False, f"visible rooms cross requested room split: rooms={detected_rooms}, mapped={sorted(str(x) for x in mapped_splits)}", [], {"bbox_stats": stats}

    partial_ids = [row["human_id"] for row in detections if row.get("visibility") == "partially_occluded"]
    truncated_ids = [row["human_id"] for row in detections if row.get("truncated") is True]
    tags: list[str] = []
    if len(detections) == 1:
        tags.append("single_person")
    if len(detections) >= 2:
        tags.append("multiple_people")
    if partial_ids:
        tags.append("partially_occluded")
    if any(row["height_px"] < 40.0 for row in stats):
        tags.append("small_target")
    if not detections:
        tags.append("negative")

    if primary == "clear_single_person":
        passed = bool(
            len(detections) == 1
            and target_detection is not None
            and not partial_ids
            and not truncated_ids
            and target_detection["bbox_stats"]["height_px"] >= 40.0
        )
        reason = "exactly one clear, nontruncated target with height >=40px" if passed else (
            f"clear-single predicate failed: detections={len(detections)}, target={target_detection is not None}, "
            f"partial={partial_ids}, truncated={truncated_ids}"
        )
    elif primary == "multiple_people":
        passed = len(detections) >= 2
        reason = f"verified detections={len(detections)}, required>=2"
    elif primary == "partially_occluded":
        goal_pass, goal_reason = goal_matches(goal, candidate, annotations, truth)
        passed = bool(goal_pass and target_detection is not None)
        reason = goal_reason
    elif primary == "small_target":
        lower, upper = (float(value) for value in config["batch"]["small_target_height_range_px"])
        target_height = target_detection["bbox_stats"]["height_px"] if target_detection else None
        passed = bool(target_height is not None and lower <= target_height < upper)
        reason = f"target height={target_height}, required [{lower},{upper})"
    elif primary == "negative":
        passed, reason = goal_matches(goal, candidate, annotations, truth)
    elif primary == "fully_occluded":
        target_label = next(
            (label for label, row in truth.items() if row["human_id"] == target_id), None
        )
        goal_pass, goal_reason = goal_matches(goal, candidate, annotations, truth)
        passed = bool(
            goal_pass
            and not detections
            and not visible
        )
        reason = (
            f"{goal_reason}; zero scene detections. Confirmation uses all nine "
            "in-frustum target rays blocked by structural wall plus synchronized "
            "zero RGB-instance/visible-box evidence; Gazebo full_2d does not report "
            "a box through an opaque wall."
        )
        if passed:
            tags.append("fully_occluded_confirmed")
    else:  # pragma: no cover - guarded schedule
        return False, f"unsupported primary goal {primary}", tags, {"bbox_stats": stats}

    evidence = {
        "visible_label_ids": sorted(visible),
        "exported_label_ids": sorted(exported),
        "detected_rooms": detected_rooms,
        "partial_human_ids": partial_ids,
        "truncated_human_ids": truncated_ids,
        "bbox_stats": stats,
        "target_human_id": target_id,
    }
    return passed, reason, sorted(set(tags)), evidence


def _view_evidence(
    target_id: str | None,
    detections: list[dict[str, Any]],
    humans: list[dict[str, Any]],
    sensor_pose: list[float],
) -> dict[str, Any]:
    if not target_id:
        return {}
    target = next((row for row in humans if row["human_id"] == target_id), None)
    if not target:
        return {}
    centre = [float(value) for value in target["centre_m"]]
    dx, dy, dz = sensor_pose[0] - centre[0], sensor_pose[1] - centre[1], sensor_pose[2] - centre[2]
    distance_xy = math.hypot(dx, dy)
    target_yaw = float(target["world_rpy_rad"][2])
    camera_bearing_from_target = math.atan2(dy, dx)
    relative = _normalise_angle(camera_bearing_from_target - target_yaw)
    degrees = math.degrees(relative)
    absolute = abs(degrees)
    if absolute <= 30.0:
        sector = "front"
    elif absolute >= 150.0:
        sector = "rear"
    elif 60.0 <= degrees <= 120.0:
        sector = "left"
    elif -120.0 <= degrees <= -60.0:
        sector = "right"
    else:
        sector = "oblique"
    return {
        "target_distance_3d_m": math.sqrt(dx * dx + dy * dy + dz * dz),
        "target_distance_horizontal_m": distance_xy,
        "human_world_yaw_rad": target_yaw,
        "camera_bearing_from_human_rad": camera_bearing_from_target,
        "relative_view_angle_rad": relative,
        "relative_view_angle_deg": degrees,
        "actual_view_sector": sector,
        "sector_convention": "human local +X is front; bearing is human-to-camera in the Gazebo world XY plane",
    }


def _dedupe_reason(
    rgb: np.ndarray,
    candidate: dict[str, Any],
    detections: list[dict[str, Any]],
    accepted_index: list[dict[str, Any]],
    config: dict[str, Any],
) -> tuple[str | None, dict[str, Any]]:
    pixel_hash = _pixel_sha(rgb)
    dhash = _dhash(rgb)
    body = _candidate_body_pose(candidate)
    signature = tuple(sorted(row["human_id"] for row in detections))
    target = _target_human_id(candidate.get("goal", {}), candidate)
    evidence: dict[str, Any] = {
        "rgb_pixel_sha256": pixel_hash,
        "dhash64": dhash,
        "visible_identity_signature": list(signature),
        "algorithm": "exact decoded RGB SHA-256 plus 64-bit dHash with identity and close-pose gate",
        "near_duplicate_thresholds": {
            "dhash_hamming_max": int(config["batch"]["near_duplicate_dhash_max_distance"]),
            "camera_translation_max_m": float(config["batch"]["near_duplicate_pose_distance_m"]),
            "camera_yaw_max_deg": float(config["batch"]["near_duplicate_yaw_distance_deg"]),
        },
    }
    for previous in accepted_index:
        if previous["pixel_sha256"] == pixel_hash:
            evidence["nearest"] = {"sample_id": previous["sample_id"], "kind": "exact"}
            return f"exact decoded-pixel duplicate of {previous['sample_id']}", evidence
    threshold = int(config["batch"]["near_duplicate_dhash_max_distance"])
    pose_limit = float(config["batch"]["near_duplicate_pose_distance_m"])
    yaw_limit = math.radians(float(config["batch"]["near_duplicate_yaw_distance_deg"]))
    nearest: tuple[int, dict[str, Any], float, float] | None = None
    for previous in accepted_index:
        if tuple(previous["signature"]) != signature:
            continue
        if target and previous.get("target") not in {None, target}:
            continue
        hamming = _hamming_hex(previous["dhash64"], dhash)
        dx = float(previous["body_pose"][0]) - body[0]
        dy = float(previous["body_pose"][1]) - body[1]
        dz = float(previous["body_pose"][2]) - body[2]
        distance = math.sqrt(dx * dx + dy * dy + dz * dz)
        yaw_distance = abs(_normalise_angle(float(previous["body_pose"][3]) - body[3]))
        if nearest is None or hamming < nearest[0]:
            nearest = (hamming, previous, distance, yaw_distance)
        if hamming <= threshold and distance <= pose_limit and yaw_distance <= yaw_limit:
            evidence["nearest"] = {
                "sample_id": previous["sample_id"],
                "kind": "near",
                "dhash_hamming": hamming,
                "translation_m": distance,
                "yaw_distance_deg": math.degrees(yaw_distance),
            }
            return f"near duplicate of {previous['sample_id']}", evidence
    if nearest:
        evidence["nearest"] = {
            "sample_id": nearest[1]["sample_id"],
            "kind": "accepted_distinct",
            "dhash_hamming": nearest[0],
            "translation_m": nearest[2],
            "yaw_distance_deg": math.degrees(nearest[3]),
        }
    return None, evidence


def _pose_occupancy_key(candidate: dict[str, Any]) -> list[Any]:
    """Return the exact coarse viewpoint key used by the final validator."""

    body = _candidate_body_pose(candidate)
    room = str(
        candidate.get("capture_room")
        or candidate.get("batch", {}).get("capture_room")
        or candidate.get("target_room")
        or "unknown"
    )
    return [
        room,
        round(float(body[0]) * 50),
        round(float(body[1]) * 50),
        round(float(body[2]) * 50),
        round(float(body[3]) * 180.0 / math.pi * 2),
    ]


def _registry_lock(registry_path: Path) -> tuple[Any, dict[str, Any]]:
    """Exclusively lock and load an atomically replaced JSON registry."""

    lock_path = registry_path.with_name(f"{registry_path.name}.lock")
    lock_path.parent.mkdir(parents=True, exist_ok=True)
    handle = lock_path.open("a+")
    fcntl.flock(handle.fileno(), fcntl.LOCK_EX)
    try:
        registry = json.loads(registry_path.read_text(encoding="utf-8"))
        if not isinstance(registry, dict) or registry.get("schema_version") != "1.0":
            raise CaptureError(f"Invalid global dedupe registry: {registry_path}")
        if not isinstance(registry.get("entries"), dict):
            raise CaptureError(f"Global dedupe registry has no entries map: {registry_path}")
        return handle, registry
    except BaseException:
        fcntl.flock(handle.fileno(), fcntl.LOCK_UN)
        handle.close()
        raise


def _registry_unlock(handle: Any) -> None:
    fcntl.flock(handle.fileno(), fcntl.LOCK_UN)
    handle.close()


def _claim_global_dedupe(
    registry_path: Path,
    sample_id: str,
    requirement: dict[str, Any],
    shard_id: str,
    rgb: np.ndarray,
    candidate: dict[str, Any],
    detections: list[dict[str, Any]],
    config: dict[str, Any],
) -> tuple[str | None, dict[str, Any], str | None]:
    """Reserve a globally distinct candidate while holding the registry lock."""

    handle, registry = _registry_lock(registry_path)
    try:
        entries: dict[str, dict[str, Any]] = registry["entries"]
        existing = entries.get(sample_id)
        reclaimed = False
        if existing is not None:
            same_owner = (
                str(existing.get("shard_id")) == shard_id
                and str(existing.get("requirement_id")) == str(requirement["requirement_id"])
            )
            if existing.get("status") == "committed" or not same_owner:
                raise CaptureError(f"Global dedupe sample ownership conflict for {sample_id}")
            # A reservation without a local manifest commit is recoverable.
            entries.pop(sample_id)
            reclaimed = True

        accepted_index = [
            {
                "sample_id": row_id,
                "pixel_sha256": row["pixel_sha256"],
                "dhash64": row["dhash64"],
                "signature": row["signature"],
                "body_pose": row["body_pose"],
                "target": row.get("target"),
            }
            for row_id, row in entries.items()
            if row_id != sample_id
        ]
        reason, evidence = _dedupe_reason(
            rgb, candidate, detections, accepted_index, config
        )
        pose_key = _pose_occupancy_key(candidate)
        if reason is None:
            for row_id, row in entries.items():
                if row_id == sample_id:
                    continue
                if row.get("pose_occupancy_key") == pose_key:
                    reason = f"coarse viewpoint duplicate of {row_id} (2 cm / 0.5 deg bin)"
                    evidence["nearest"] = {
                        "sample_id": row_id,
                        "kind": "viewpoint_bin",
                        "pose_occupancy_key": pose_key,
                    }
                    break
        if reason is not None:
            if reclaimed:
                registry["updated_utc"] = utc_now()
                atomic_write_json(registry_path, registry)
            return reason, evidence, None

        token = uuid.uuid4().hex
        entries[sample_id] = {
            "sample_id": sample_id,
            "requirement_id": requirement["requirement_id"],
            "shard_id": shard_id,
            "status": "reserved",
            "reservation_token": token,
            "pixel_sha256": evidence["rgb_pixel_sha256"],
            "dhash64": evidence["dhash64"],
            "signature": evidence["visible_identity_signature"],
            "body_pose": _candidate_body_pose(candidate),
            "target": _target_human_id(candidate.get("goal", {}), candidate),
            "capture_room": pose_key[0],
            "pose_occupancy_key": pose_key,
            "reserved_utc": utc_now(),
        }
        registry["updated_utc"] = utc_now()
        atomic_write_json(registry_path, registry)
        return None, evidence, token
    finally:
        _registry_unlock(handle)


def _commit_global_dedupe(
    registry_path: Path,
    sample_id: str,
    shard_id: str,
    reservation_token: str,
    metadata_sha256: str,
) -> None:
    handle, registry = _registry_lock(registry_path)
    try:
        row = registry["entries"].get(sample_id)
        if not isinstance(row, dict):
            raise CaptureError(f"Missing global dedupe reservation for {sample_id}")
        if str(row.get("shard_id")) != shard_id:
            raise CaptureError(f"Global dedupe owner mismatch for {sample_id}")
        if str(row.get("reservation_token")) != reservation_token:
            raise CaptureError(f"Global dedupe token mismatch for {sample_id}")
        row["status"] = "committed"
        row["metadata_sha256"] = metadata_sha256
        row["committed_utc"] = utc_now()
        registry["updated_utc"] = utc_now()
        atomic_write_json(registry_path, registry)
    finally:
        _registry_unlock(handle)


def _manifest_index(records: Iterable[dict[str, Any]], batch_dir: Path) -> list[dict[str, Any]]:
    result: list[dict[str, Any]] = []
    for row in records:
        metadata_path = batch_dir / str(row["paths"]["metadata"])
        metadata = json.loads(metadata_path.read_text(encoding="utf-8"))
        result.append(
            {
                "sample_id": row["sample_id"],
                "pixel_sha256": metadata["deduplication"]["rgb_pixel_sha256"],
                "dhash64": metadata["deduplication"]["dhash64"],
                "signature": metadata["deduplication"]["visible_identity_signature"],
                "body_pose": metadata["camera"]["body_pose_world"]["position_m"]
                + [metadata["camera"]["body_pose_world"]["rpy_rad"][2]],
                "target": metadata.get("target", {}).get("human_id"),
            }
        )
    return result


def _load_success_templates(
    records: Iterable[dict[str, Any]], batch_dir: Path
) -> dict[tuple[str, str], list[dict[str, Any]]]:
    templates: dict[tuple[str, str], list[dict[str, Any]]] = defaultdict(list)
    for row in records:
        metadata = json.loads(
            (batch_dir / str(row["paths"]["metadata"])).read_text(encoding="utf-8")
        )
        target_id = metadata.get("target", {}).get("human_id")
        sensor = metadata.get("camera", {}).get("sensor_pose_world", {})
        position = sensor.get("position_m")
        rpy = sensor.get("rpy_rad")
        if not target_id or not isinstance(position, list) or not isinstance(rpy, list):
            continue
        primary = str(metadata.get("primary_goal", row.get("primary_goal", "")))
        split = str(metadata.get("split", row.get("split", "")))
        templates[(primary, split)].append(
            {
                "sample_id": str(row["sample_id"]),
                "target_id": str(target_id),
                "capture_room": metadata.get("capture_room"),
                "sensor_pose": [*position, rpy[2]],
                "target_pose_type": metadata.get("target", {}).get("pose_type"),
            }
        )
    return templates


def _verify_manifest(
    records: list[dict[str, Any]], batch_dir: Path, schedule_start: int = 0
) -> None:
    expected_ids = [
        f"{index:06d}"
        for index in range(schedule_start + 1, schedule_start + len(records) + 1)
    ]
    if [str(row.get("sample_id")) for row in records] != expected_ids:
        raise CaptureError("Manifest sample IDs are not contiguous from 000001")
    for row in records:
        hashes = row.get("hashes", {})
        for key, path_key in (
            ("image_sha256", "image"),
            ("label_sha256", "label"),
            ("mask_sha256", "instance_mask"),
            ("overlay_sha256", "overlay"),
            ("metadata_sha256", "metadata"),
        ):
            path = batch_dir / str(row["paths"][path_key])
            if not path.is_file():
                raise CaptureError(f"Manifest artifact missing for {row['sample_id']}: {path}")
            if sha256_file(path) != hashes.get(key):
                raise CaptureError(f"Manifest hash mismatch for {row['sample_id']} {path_key}")


def _quarantine_orphans(batch_dir: Path, records: list[dict[str, Any]]) -> list[str]:
    capture_root = batch_dir / ".capture"
    expected = {
        str((batch_dir / path).resolve())
        for row in records
        for path in row.get("paths", {}).values()
    }
    orphans: list[Path] = []
    for directory in ("images", "labels", "instance_masks", "overlays", "metadata"):
        folder = capture_root / directory
        if not folder.exists():
            continue
        for path in folder.iterdir():
            if path.is_file() and str(path.resolve()) not in expected:
                orphans.append(path)
    if not orphans:
        return []
    quarantine = batch_dir / ".quarantine" / datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S_%fZ")
    quarantine.mkdir(parents=True, exist_ok=False)
    moved: list[str] = []
    for path in orphans:
        destination = quarantine / f"{path.parent.name}_{path.name}"
        os.replace(path, destination)
        moved.append(str(destination.relative_to(batch_dir)))
    return moved


def _initialise_batch(
    batch_dir: Path,
    config_path: Path,
    config: dict[str, Any],
    seed: int,
    count: int,
    resume: bool,
    output_root: Path,
    schedule_start: int = 0,
) -> tuple[dict[str, Any], list[dict[str, Any]]]:
    state_dir = batch_dir / ".state"
    progress_path = state_dir / "progress.json"
    manifest_path = batch_dir / "manifest.jsonl"
    if resume:
        if not progress_path.is_file():
            raise CaptureError(f"Cannot resume without {progress_path}")
        progress = json.loads(progress_path.read_text(encoding="utf-8"))
        if int(progress["seed"]) != seed:
            raise CaptureError("Resume seed differs from the preserved batch")
        if progress["config_sha256"] != sha256_file(config_path):
            raise CaptureError("Resume config hash differs from the preserved batch")
        if int(progress.get("schedule_start", 0)) != schedule_start:
            raise CaptureError("Resume schedule start differs from the preserved shard")
        records = _read_manifest_with_tail_recovery(manifest_path, state_dir)
        _verify_manifest(records, batch_dir, schedule_start)
        moved = _quarantine_orphans(batch_dir, records)
        if moved:
            append_jsonl_fsync(state_dir / "recovery_events.jsonl", {
                "utc": utc_now(), "event": "quarantined_unmanifested_artifacts", "paths": moved
            })
        if count < len(records):
            raise CaptureError(f"Requested count {count} is below already accepted {len(records)}")
        if (
            schedule_start == 0
            and len(records) >= 30
            and count > 30
            and not (state_dir / "gate_30_pass.json").is_file()
        ):
            raise CaptureError("The 30-image gate has not passed; run batch_finalize.py --checkpoint 30 first")
        manifest_last = str(records[-1]["sample_id"]) if records else None
        if (
            int(progress.get("accepted_count", 0)) != len(records)
            or progress.get("last_committed_sample_id") != manifest_last
        ):
            append_jsonl_fsync(state_dir / "recovery_events.jsonl", {
                "utc": utc_now(),
                "event": "manifest_commit_reconciled_ahead_of_progress",
                "progress_accepted_before": progress.get("accepted_count"),
                "manifest_accepted": len(records),
                "manifest_last_sample_id": manifest_last,
            })
            progress["current_requirement_attempt"] = 0
            progress["last_committed_sample_id"] = manifest_last
            if manifest_path.is_file():
                progress["last_manifest_sha256"] = sha256_file(manifest_path)
        progress["requested_count"] = count
        progress["accepted_count"] = len(records)
        progress["status"] = "RESUMING"
        progress["updated_utc"] = utc_now()
        atomic_write_json(progress_path, progress)
        return progress, records

    if batch_dir.exists():
        raise FileExistsError(f"Refusing to overwrite existing batch: {batch_dir}")
    for directory in (
        ".state", ".capture/images", ".capture/labels", ".capture/instance_masks",
        ".capture/overlays", ".capture/metadata", "evidence", "reports",
    ):
        (batch_dir / directory).mkdir(parents=True, exist_ok=True)
    progress = {
        "schema_version": "1.0",
        "run_name": batch_dir.name,
        "created_utc": utc_now(),
        "updated_utc": utc_now(),
        "seed": seed,
        "requested_count": count,
        "formal_target_count": FORMAL_COUNT,
        "schedule_start": schedule_start,
        "schedule_stop_exclusive": schedule_start + count,
        "accepted_count": 0,
        "render_attempt_count": 0,
        "geometry_rejection_count": 0,
        "current_requirement_attempt": 0,
        "capture_session_count": 0,
        "status": "INITIALISED",
        "config_path": str(config_path),
        "config_sha256": sha256_file(config_path),
        "protected_before": _protected_hashes(config, output_root),
    }
    atomic_write_json(progress_path, progress)
    shutil.copyfile(config_path, batch_dir / "config_snapshot.yaml")
    return progress, []


def _append_failure(path: Path, row: dict[str, Any]) -> None:
    append_jsonl_fsync(path, {"utc": utc_now(), **row})


def capture_batch(
    config_path: Path,
    output_root: Path,
    run_name: str,
    seed: int,
    count: int,
    resume: bool = False,
    *,
    schedule_start: int = 0,
    batch_dir_override: Path | None = None,
    logical_run_name: str | None = None,
    baseline_batch_dir: Path | None = None,
    baseline_count: int | None = None,
    baseline_manifest_sha256: str | None = None,
    shard_id: str | None = None,
    global_dedupe_registry: Path | None = None,
) -> Path:
    if not re.fullmatch(r"batch_\d{8}_\d{6}", run_name):
        raise CaptureError(f"Unsafe batch run name: {run_name}")
    config_path = config_path.resolve()
    config = load_config(config_path)
    output_root = output_root.resolve()
    output_root.mkdir(parents=True, exist_ok=True)
    if schedule_start < 0 or count < 1 or schedule_start + count > FORMAL_COUNT:
        raise CaptureError(
            f"Capture range must be inside 1..{FORMAL_COUNT}: "
            f"start={schedule_start}, count={count}"
        )
    is_shard = batch_dir_override is not None
    if is_shard and not all(
        value is not None
        for value in (
            logical_run_name, baseline_batch_dir, baseline_count,
            baseline_manifest_sha256, shard_id, global_dedupe_registry,
        )
    ):
        raise CaptureError("Shard capture requires logical run, baseline, shard ID and global registry")
    if not is_shard and any(
        value is not None
        for value in (
            logical_run_name, baseline_batch_dir, baseline_count,
            baseline_manifest_sha256, shard_id, global_dedupe_registry,
        )
    ):
        raise CaptureError("Parallel shard options require batch_dir_override")
    if not is_shard and schedule_start != 0:
        raise CaptureError("Nonzero schedule_start is valid only for an isolated shard")
    batch_dir = (
        batch_dir_override.resolve()
        if batch_dir_override is not None
        else output_root / run_name
    )
    if not is_shard:
        parallel_plan = batch_dir / ".parallel" / "plan.json"
        if parallel_plan.is_file():
            try:
                plan_status = str(
                    json.loads(parallel_plan.read_text(encoding="utf-8")).get("status", "")
                )
            except (OSError, UnicodeError, json.JSONDecodeError) as error:
                raise CaptureError(f"Unreadable parallel capture plan: {error}") from error
            if plan_status in {"ACTIVE", "READY_TO_MERGE", "MERGING"}:
                raise CaptureError(
                    "Sequential resume is locked while the parallel capture plan is active"
                )
    metadata_run_name = logical_run_name or run_name
    operation_lock_path = (
        batch_dir.parent / f".{shard_id}.capture.lock"
        if is_shard
        else output_root / f".{run_name}.capture.lock"
    )
    operation_lock_path.parent.mkdir(parents=True, exist_ok=True)
    operation_lock = operation_lock_path.open("a+")
    try:
        fcntl.flock(operation_lock.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError as error:
        operation_lock.close()
        raise CaptureError(f"Another capture process owns {operation_lock_path}") from error
    minimum_free = int(config["batch"]["minimum_free_disk_bytes"])
    disk_start = _disk_evidence(output_root, minimum_free)
    progress, records = _initialise_batch(
        batch_dir, config_path, config, seed, count, resume, output_root, schedule_start
    )
    schedule = build_requirement_schedule(schedule_start + count)[schedule_start:]
    baseline_records: list[dict[str, Any]] = []
    baseline_manifest_hash: str | None = None
    if is_shard:
        assert baseline_batch_dir is not None and baseline_count is not None
        baseline_batch_dir = baseline_batch_dir.resolve()
        baseline_manifest = baseline_batch_dir / ".parallel" / "baseline_manifest.jsonl"
        baseline_records = _read_jsonl(baseline_manifest)
        if len(baseline_records) != int(baseline_count):
            raise CaptureError(
                f"Frozen baseline count changed: expected {baseline_count}, found {len(baseline_records)}"
            )
        _verify_manifest(baseline_records, baseline_batch_dir)
        baseline_manifest_hash = sha256_file(baseline_manifest)
        if baseline_manifest_hash != baseline_manifest_sha256:
            raise CaptureError("Frozen baseline manifest hash differs from the parallel plan")
        stored_baseline_hash = progress.get("baseline_manifest_sha256")
        if stored_baseline_hash not in (None, baseline_manifest_hash):
            raise CaptureError("Frozen baseline manifest hash changed")
        progress["baseline_count"] = int(baseline_count)
        progress["baseline_manifest_sha256"] = baseline_manifest_hash
        progress["logical_run_name"] = metadata_run_name
        progress["parallel_shard_id"] = shard_id
        progress["global_dedupe_registry"] = str(global_dedupe_registry)

    if len(records) >= count:
        if is_shard:
            assert global_dedupe_registry is not None and shard_id is not None
            for row in records:
                metadata = json.loads(
                    (batch_dir / str(row["paths"]["metadata"])).read_text(encoding="utf-8")
                )
                token = metadata.get("attempt", {}).get("global_dedupe_reservation_token")
                if not token:
                    raise CaptureError(
                        f"Shard metadata {row['sample_id']} lacks global dedupe reservation token"
                    )
                _commit_global_dedupe(
                    global_dedupe_registry, str(row["sample_id"]), shard_id,
                    str(token), str(row["hashes"]["metadata_sha256"]),
                )
        protected_after = _protected_hashes(config, output_root)
        if protected_after != progress["protected_before"]:
            raise CaptureError("Protected inputs changed before completed-range resume")
        atomic_write_json(batch_dir / "evidence" / "source_integrity.json", {
            "status": "PASS", "before": progress["protected_before"],
            "after": protected_after, "all_unchanged": True,
        })
        progress["status"] = (
            "SHARD_CAPTURE_COMPLETE_PENDING_MERGE"
            if is_shard
            else ("AWAITING_STAGE1_VALIDATION" if count == 30 else "CAPTURE_COMPLETE_PENDING_FINAL_VALIDATION")
        )
        progress["accepted_count"] = len(records)
        progress["protected_after"] = protected_after
        progress["last_manifest_sha256"] = sha256_file(batch_dir / "manifest.jsonl")
        progress["updated_utc"] = utc_now()
        atomic_write_json(batch_dir / ".state" / "progress.json", progress)
        fcntl.flock(operation_lock.fileno(), fcntl.LOCK_UN)
        operation_lock.close()
        return batch_dir

    state_dir = batch_dir / ".state"
    progress_path = state_dir / "progress.json"
    manifest_path = batch_dir / "manifest.jsonl"
    failures_path = state_dir / "failed_attempts.jsonl"
    disk_path = batch_dir / "evidence" / "disk_checks.jsonl"
    append_jsonl_fsync(disk_path, disk_start)
    session_prefix = f"{shard_id}_" if shard_id else ""
    capture_session_id = (
        f"{session_prefix}session_{int(progress.get('capture_session_count', 0)) + 1:04d}_"
        f"{uuid.uuid4().hex[:8]}"
    )
    progress["capture_session_count"] = int(progress.get("capture_session_count", 0)) + 1
    progress["active_capture_session_id"] = capture_session_id
    progress["status"] = "PREPARING_RUNTIME"
    progress["updated_utc"] = utc_now()
    atomic_write_json(progress_path, progress)

    runtime_root = Path(tempfile.mkdtemp(prefix="uav_batch_runtime_", dir="/tmp"))
    session: GazeboCaptureSession | None = None
    accepted_index: list[dict[str, Any]] = []
    try:
        derivation_with_map = prepare(config_path, runtime_root)
        id_map_rows = list(derivation_with_map["id_map"])
        derivation = {key: value for key, value in derivation_with_map.items() if key != "id_map"}
        truth = load_truth(config, id_map_rows)
        _write_id_map(batch_dir / "id_map.csv", id_map_rows)
        if not (batch_dir / "world_derivation.json").exists():
            atomic_write_json(batch_dir / "world_derivation.json", derivation)
        accepted_index = []
        success_templates: dict[tuple[str, str], list[dict[str, Any]]] = defaultdict(list)
        if baseline_records:
            assert baseline_batch_dir is not None
            accepted_index.extend(_manifest_index(baseline_records, baseline_batch_dir))
            for key, values in _load_success_templates(
                baseline_records, baseline_batch_dir
            ).items():
                success_templates[key].extend(values)
        accepted_index.extend(_manifest_index(records, batch_dir))
        for key, values in _load_success_templates(records, batch_dir).items():
            success_templates[key].extend(values)
        if is_shard and records:
            assert global_dedupe_registry is not None and shard_id is not None
            for row in records:
                metadata = json.loads(
                    (batch_dir / str(row["paths"]["metadata"])).read_text(encoding="utf-8")
                )
                token = metadata.get("attempt", {}).get("global_dedupe_reservation_token")
                if not token:
                    raise CaptureError(
                        f"Shard metadata {row['sample_id']} lacks global dedupe reservation token"
                    )
                _commit_global_dedupe(
                    global_dedupe_registry,
                    str(row["sample_id"]),
                    shard_id,
                    str(token),
                    str(row["hashes"]["metadata_sha256"]),
                )
        generator = BatchCandidateGenerator(config_path, seed)
        room_split = {str(key): str(value) for key, value in config["batch"]["room_split"].items()}
        max_attempts = int(config["batch"]["maximum_attempts_per_requirement"])
        progress["status"] = "CAPTURING"
        progress["updated_utc"] = utc_now()
        atomic_write_json(progress_path, progress)

        session = GazeboCaptureSession(
            config,
            runtime_root,
            batch_dir / "evidence" / f"gazebo_server_{capture_session_id}.log",
        )
        with session:
            while len(records) < count:
                requirement = schedule[len(records)]
                sample_id = f"{schedule_start + len(records) + 1:06d}"
                primary = str(requirement["primary_goal"])
                attempt_start = int(progress.get("current_requirement_attempt", 0))
                accepted_payload: dict[str, Any] | None = None
                for attempt in range(attempt_start, max_attempts):
                    progress["current_requirement_attempt"] = attempt + 1
                    candidate = None
                    template_key = (primary, str(requirement["split"]))
                    templates = success_templates.get(template_key, [])
                    requested_pose = requirement.get("pose_type")
                    pose_templates = [
                        item for item in templates
                        if not requested_pose or item.get("target_pose_type") == requested_pose
                    ]
                    eligible_templates = (
                        pose_templates
                        if pose_templates and attempt < 8
                        else (templates if attempt >= 8 or not requested_pose else [])
                    )
                    if (
                        primary in {
                            "clear_single_person", "small_target",
                            "partially_occluded", "multiple_people",
                        }
                        and eligible_templates
                        and attempt >= 1
                    ):
                        template = eligible_templates[
                            (int(requirement["sample_index"]) + attempt) % len(eligible_templates)
                        ]
                        candidate = generator.candidate_from_template(
                            primary,
                            str(requirement["split"]),
                            requirement,
                            attempt,
                            template,
                        )
                    if candidate is None:
                        candidate = generator.candidate(
                            primary,
                            str(requirement["split"]),
                            requirement=requirement,
                            attempt_index=attempt,
                        )
                    if candidate is None:
                        progress["geometry_rejection_count"] = int(progress.get("geometry_rejection_count", 0)) + 1
                        _append_failure(failures_path, {
                            "requirement_id": requirement["requirement_id"],
                            "primary_goal": primary,
                            "split": requirement["split"],
                            "attempt_index": attempt,
                            "stage": "geometry",
                            "reason": "no collision-free, path-validated candidate returned",
                        })
                        if (attempt + 1) % 20 == 0:
                            progress["updated_utc"] = utc_now()
                            atomic_write_json(progress_path, progress)
                        continue

                    geometry = _geometry_from_candidate(candidate)
                    if not geometry["pose_collision_free"] or not geometry["reachable"] or not geometry["path_verified"]:
                        _append_failure(failures_path, {
                            "requirement_id": requirement["requirement_id"],
                            "primary_goal": primary,
                            "split": requirement["split"],
                            "attempt_index": attempt,
                            "candidate_id": candidate.get("candidate_id"),
                            "stage": "geometry_contract",
                            "reason": f"candidate geometry contract failed: {geometry}",
                        })
                        continue

                    progress["render_attempt_count"] = int(progress.get("render_attempt_count", 0)) + 1
                    body_pose = _candidate_body_pose(candidate)
                    pose_result: dict[str, Any] | None = None
                    frame_data: dict[str, Any] | None = None
                    restoration: dict[str, Any] | None = None
                    try:
                        pose_result = session.set_body_pose(body_pose)
                        frame_data = session.capture_synchronized()
                        streams = frame_data["streams"]
                        rgb = decode_gazebo_rgb(streams["rgb"])
                        mask = decode_semantic_label_map(streams["mask"])
                        visible = decode_labeled_boxes(streams["visible_boxes"], maximum_corner_inclusive=True)
                        full = decode_labeled_boxes(streams["full_boxes"], maximum_corner_inclusive=False)
                        policy = AnnotationPolicy(
                            visible_box_edge_tolerance_px=2.0,
                            minimum_mask_visible_iou=float(config["capture"]["visible_box_iou_threshold"]),
                            full_visible_edge_tolerance_px=float(config["capture"]["partial_bbox_edge_delta_px"]),
                            minimum_visible_pixels=int(config["capture"]["min_visible_pixels"]),
                        )
                        annotations = build_frame_annotations(mask, visible, full, truth, policy=policy)
                        measured_infos = _validate_camera_info(config, streams)
                        sensor_pose = sensor_pose_from_body(config, body_pose)
                        goal = _goal_for_candidate(primary, requirement, candidate)
                        humans, detections = _annotation_people(
                            annotations, truth, sensor_pose, config["camera"], goal, candidate
                        )
                        restoration = session.restore_home()
                    except Exception as error:
                        if restoration is None:
                            try:
                                restoration = session.restore_home()
                            except Exception as restore_error:  # session may be unusable
                                restoration = {"home_pose_verified": False, "error": repr(restore_error)}
                        _append_failure(failures_path, {
                            "requirement_id": requirement["requirement_id"],
                            "primary_goal": primary,
                            "split": requirement["split"],
                            "attempt_index": attempt,
                            "candidate_id": candidate.get("candidate_id"),
                            "stage": "render_or_annotation",
                            "reason": f"{type(error).__name__}: {error}",
                            "restoration": restoration,
                        })
                        continue

                    passed, reason, scene_tags, acceptance_evidence = _render_acceptance(
                        primary, requirement, candidate, annotations, detections,
                        truth, room_split, config,
                    )
                    if not passed:
                        _append_failure(failures_path, {
                            "requirement_id": requirement["requirement_id"],
                            "primary_goal": primary,
                            "split": requirement["split"],
                            "attempt_index": attempt,
                            "candidate_id": candidate.get("candidate_id"),
                            "stage": "authoritative_render_acceptance",
                            "reason": reason,
                            "stamp": _stamp_dict(frame_data["stamp"]),
                            "visible_label_ids": list(annotations.visible_label_ids),
                            "exported_label_ids": list(annotations.exported_label_ids),
                            "bbox_stats": acceptance_evidence.get("bbox_stats", []),
                        })
                        continue

                    duplicate_reason, dedupe = _dedupe_reason(
                        rgb, candidate, detections, accepted_index, config
                    )
                    if duplicate_reason:
                        _append_failure(failures_path, {
                            "requirement_id": requirement["requirement_id"],
                            "primary_goal": primary,
                            "split": requirement["split"],
                            "attempt_index": attempt,
                            "candidate_id": candidate.get("candidate_id"),
                            "stage": "deduplication",
                            "reason": duplicate_reason,
                            "deduplication": dedupe,
                        })
                        continue

                    global_reservation_token: str | None = None
                    if is_shard:
                        assert global_dedupe_registry is not None and shard_id is not None
                        duplicate_reason, dedupe, global_reservation_token = _claim_global_dedupe(
                            global_dedupe_registry,
                            sample_id,
                            requirement,
                            shard_id,
                            rgb,
                            candidate,
                            detections,
                            config,
                        )
                        if duplicate_reason:
                            _append_failure(failures_path, {
                                "requirement_id": requirement["requirement_id"],
                                "primary_goal": primary,
                                "split": requirement["split"],
                                "parallel_shard_id": shard_id,
                                "attempt_index": attempt,
                                "candidate_id": candidate.get("candidate_id"),
                                "stage": "global_deduplication",
                                "reason": duplicate_reason,
                                "deduplication": dedupe,
                            })
                            continue

                    accepted_payload = {
                        "candidate": candidate,
                        "geometry": geometry,
                        "body_pose": body_pose,
                        "sensor_pose": sensor_pose,
                        "pose_result": pose_result,
                        "frame_data": frame_data,
                        "streams": streams,
                        "rgb": rgb,
                        "mask": mask,
                        "annotations": annotations,
                        "humans": humans,
                        "detections": detections,
                        "measured_infos": measured_infos,
                        "restoration": restoration,
                        "attempt_index": attempt,
                        "acceptance_reason": reason,
                        "acceptance_evidence": acceptance_evidence,
                        "scene_tags": scene_tags,
                        "deduplication": dedupe,
                        "global_dedupe_reservation_token": global_reservation_token,
                    }
                    break

                if accepted_payload is None:
                    progress["status"] = "FAILED_MAX_RETRIES"
                    progress["failed_requirement"] = requirement
                    progress["updated_utc"] = utc_now()
                    atomic_write_json(progress_path, progress)
                    raise CaptureError(
                        f"No reliable candidate for {requirement['requirement_id']} "
                        f"({primary}/{requirement['split']}) after {max_attempts} attempts"
                    )

                payload = accepted_payload
                capture_root = batch_dir / ".capture"
                image_path = capture_root / "images" / f"{sample_id}.png"
                label_path = capture_root / "labels" / f"{sample_id}.txt"
                mask_path = capture_root / "instance_masks" / f"{sample_id}.png"
                overlay_path = capture_root / "overlays" / f"{sample_id}.png"
                metadata_path = capture_root / "metadata" / f"{sample_id}.json"
                image_payload = _png_bytes(payload["rgb"], "RGB")
                overlay_payload = _draw_overlay(payload["rgb"], payload["detections"], sample_id)
                write_bytes_exclusive_atomic(image_path, image_payload)
                write_yolo_labels_exclusive(label_path, payload["annotations"])
                write_label_map_png_exclusive(mask_path, payload["mask"])
                write_bytes_exclusive_atomic(overlay_path, overlay_payload)
                label_payload = label_path.read_bytes()
                mask_payload = mask_path.read_bytes()
                body_pose = payload["body_pose"]
                sensor_pose = payload["sensor_pose"]
                frame_data = payload["frame_data"]
                streams = payload["streams"]
                candidate = payload["candidate"]
                goal = _goal_for_candidate(primary, requirement, candidate)
                target_id = _target_human_id(goal, candidate)
                target_human = next(
                    (row for row in payload["humans"] if row["human_id"] == target_id), None
                )
                capture_room = str(
                    candidate.get("capture_room")
                    or candidate.get("batch", {}).get("capture_room")
                    or (target_human or {}).get("room")
                    or "unknown"
                )
                if room_split.get(capture_room) != requirement["split"]:
                    raise CaptureError(
                        f"Sampler capture room {capture_room} does not map to requested split {requirement['split']}"
                    )
                view = _view_evidence(target_id, payload["detections"], payload["humans"], sensor_pose)
                stamp = frame_data["stamp"]
                all_stamps = {
                    name: _stamp_dict(_stamp(streams[name])) for name in REQUIRED_STREAMS
                }
                metadata = {
                    "schema_version": "2.0",
                    "created_utc": utc_now(),
                    "run_id": metadata_run_name,
                    "seed": seed,
                    "sample_id": sample_id,
                    "primary_goal": primary,
                    "scene_tags": payload["scene_tags"],
                    "split": requirement["split"],
                    "capture_room": capture_room,
                    "capture_group": f"{capture_room}:{requirement['trajectory_id']}",
                    "trajectory_id": requirement["trajectory_id"],
                    "layout_id": config["world"]["source_version"],
                    "requirement": requirement,
                    "attempt": {
                        "requirement_attempt_index": payload["attempt_index"],
                        "candidate_id": candidate.get("candidate_id"),
                        "capture_session_id": capture_session_id,
                        **(
                            {
                                "parallel_shard_id": shard_id,
                                "global_dedupe_reservation_token": payload[
                                    "global_dedupe_reservation_token"
                                ],
                            }
                            if is_shard
                            else {}
                        ),
                    },
                    "target": {
                        "human_id": target_id,
                        "pose_type": (target_human or {}).get("pose_type"),
                        "room_id": (target_human or {}).get("room"),
                        "world_xyz_m": (target_human or {}).get("centre_m"),
                        **view,
                    },
                    "goal": {
                        **goal,
                        "acceptance_evidence": payload["acceptance_reason"],
                        "actual_render_evidence": payload["acceptance_evidence"],
                        "geometry_visibility_hint": (
                            candidate.get("target", {}).get("geometry_visibility_hint")
                            if isinstance(candidate.get("target"), dict) else None
                        ),
                        "fully_occluded_target_evidence": candidate.get(
                            "fully_occluded_target_evidence"
                        ),
                        "negative_prediction_evidence": candidate.get(
                            "negative_prediction_evidence"
                        ),
                    },
                    "paths": {
                        "image": _relative(image_path, batch_dir),
                        "label": _relative(label_path, batch_dir),
                        "instance_mask": _relative(mask_path, batch_dir),
                        "overlay": _relative(overlay_path, batch_dir),
                        "metadata": _relative(metadata_path, batch_dir),
                    },
                    "file_hashes": {
                        "image_sha256": _sha256_bytes(image_payload),
                        "label_sha256": _sha256_bytes(label_payload),
                        "mask_sha256": _sha256_bytes(mask_payload),
                        "overlay_sha256": _sha256_bytes(overlay_payload),
                    },
                    "deduplication": payload["deduplication"],
                    "world": {
                        "name": config["world"]["name"],
                        "source_scene_version": config["world"]["source_version"],
                        "source_world_sha256": derivation["source_world_sha256"],
                        "derived_world_sha256": derivation["derived_world_sha256"],
                        "frame": "gazebo_world",
                    },
                    "simulation": {
                        "capture_session_id": capture_session_id,
                        "stamp": _stamp_dict(stamp),
                        "iteration": frame_data["iteration"],
                        "paused": frame_data["paused"],
                        "step_size_s": frame_data["step_size_s"],
                        "step_size_source": frame_data["step_size_source"],
                    },
                    "camera": {
                        "body_pose_world": {
                            "position_m": body_pose[:3],
                            "rpy_rad": [0.0, 0.0, body_pose[3]],
                            "quaternion_xyzw": _quaternion_from_yaw(body_pose[3]),
                        },
                        "sensor_pose_world": {
                            "position_m": sensor_pose[:3],
                            "rpy_rad": [0.0, 0.0, sensor_pose[3]],
                            "quaternion_xyzw": _quaternion_from_yaw(sensor_pose[3]),
                        },
                        "world_optical_axis": [math.cos(sensor_pose[3]), math.sin(sensor_pose[3]), 0.0],
                        "optical_frame": {
                            "gazebo_axes": "+X forward, +Y left, +Z up",
                            "ros_optical_axes": "+Z forward, +X right, +Y down",
                            "rotation_optical_from_gazebo": [[0, -1, 0], [0, 0, -1], [1, 0, 0]],
                            "quaternion_xyzw_sensor_to_optical": [-0.5, 0.5, -0.5, 0.5],
                        },
                        "K": payload["measured_infos"]["rgb_info"]["K"],
                        "K_source": "synchronized Gazebo RGB CameraInfo",
                        "D": payload["measured_infos"]["rgb_info"]["D"],
                        "resolution": [config["camera"]["width"], config["camera"]["height"]],
                        "horizontal_fov_rad": config["camera"]["horizontal_fov_rad"],
                        "vertical_fov_rad": config["camera"]["vertical_fov_rad"],
                        "clip_m": [config["camera"]["near_clip_m"], config["camera"]["far_clip_m"]],
                        "update_rate_hz": config["camera"]["update_rate_hz"],
                        "encoding": config["camera"]["encoding"],
                        "measured_camera_info": payload["measured_infos"],
                    },
                    "actual_visible_human_ids": [
                        truth[label]["human_id"] for label in payload["annotations"].visible_label_ids
                    ],
                    "detections": payload["detections"],
                    "humans": payload["humans"],
                    "geometry_validation": payload["geometry"],
                    "capture_validation": {
                        "all_stream_stamps": all_stamps,
                        "exact_shared_stamp": len({json.dumps(value, sort_keys=True) for value in all_stamps.values()}) == 1,
                        "horizontal_camera_roll_pitch_rad": [0.0, 0.0],
                        "pose_service": payload["pose_result"],
                        "stale_frame_rejected": frame_data["stamp"] > frame_data["warmup_stamp"],
                        "warmup_discarded": True,
                        "warmup_stamp": _stamp_dict(frame_data["warmup_stamp"]),
                        "sensor_header_data_unique": {
                            name: _header_data(streams[name]) for name in REQUIRED_STREAMS
                        },
                    },
                    "restoration": payload["restoration"],
                    "label_policy": {
                        "yolo_class_id": 0,
                        "yolo_class_name": "game_figure",
                        "persistent_label_range": [1, 120],
                        "background_label": 0,
                        "mask_byte_index": 2,
                        "annotation_policy": asdict(payload["annotations"].policy),
                        "minimum_formal_bbox_height_px": config["batch"]["bbox_minimum_height_px"],
                    },
                }
                atomic_write_json(metadata_path, metadata)
                metadata_hash = sha256_file(metadata_path)
                manifest_record = {
                    "sample_id": sample_id,
                    "primary_goal": primary,
                    "split": requirement["split"],
                    "capture_room": capture_room,
                    "scene_tags": payload["scene_tags"],
                    "paths": metadata["paths"],
                    "stamp": metadata["simulation"]["stamp"],
                    "iteration": metadata["simulation"]["iteration"],
                    "capture_session_id": capture_session_id,
                    "visible_human_ids": metadata["actual_visible_human_ids"],
                    "detection_count": len(payload["detections"]),
                    "hashes": {**metadata["file_hashes"], "metadata_sha256": metadata_hash},
                }
                append_jsonl_fsync(manifest_path, manifest_record)
                if is_shard:
                    assert global_dedupe_registry is not None and shard_id is not None
                    token = payload.get("global_dedupe_reservation_token")
                    if not token:
                        raise CaptureError(f"Missing global dedupe token for {sample_id}")
                    _commit_global_dedupe(
                        global_dedupe_registry,
                        sample_id,
                        shard_id,
                        str(token),
                        metadata_hash,
                    )
                records.append(manifest_record)
                accepted_index.append({
                    "sample_id": sample_id,
                    "pixel_sha256": payload["deduplication"]["rgb_pixel_sha256"],
                    "dhash64": payload["deduplication"]["dhash64"],
                    "signature": payload["deduplication"]["visible_identity_signature"],
                    "body_pose": body_pose,
                    "target": target_id,
                })
                if target_id:
                    success_templates[(primary, str(requirement["split"]))].append(
                        {
                            "sample_id": sample_id,
                            "target_id": target_id,
                            "capture_room": capture_room,
                            "sensor_pose": [*sensor_pose],
                            "target_pose_type": (target_human or {}).get("pose_type"),
                        }
                    )
                progress["accepted_count"] = len(records)
                progress["current_requirement_attempt"] = 0
                progress["last_committed_sample_id"] = sample_id
                progress["last_manifest_sha256"] = sha256_file(manifest_path)
                progress["updated_utc"] = utc_now()
                progress["status"] = (
                    "AWAITING_STAGE1_VALIDATION"
                    if not is_shard and len(records) == 30 and count == 30
                    else "CAPTURING"
                )
                atomic_write_json(progress_path, progress)
                print(
                    f"BATCH PROGRESS accepted={len(records)}/{count} sample={sample_id} "
                    f"goal={primary} split={requirement['split']} attempts={payload['attempt_index'] + 1}",
                    flush=True,
                )
                if len(records) % 100 == 0:
                    append_jsonl_fsync(disk_path, _disk_evidence(output_root, minimum_free))

        # Session has been stopped by its context manager here.
        protected_after = _protected_hashes(config, output_root)
        if protected_after != progress["protected_before"]:
            raise CaptureError(
                f"Protected inputs changed during capture: before={progress['protected_before']}, after={protected_after}"
            )
        atomic_write_json(batch_dir / "evidence" / "source_integrity.json", {
            "status": "PASS", "before": progress["protected_before"],
            "after": protected_after, "all_unchanged": True,
        })
        if records:
            first_metadata = json.loads(
                (batch_dir / records[0]["paths"]["metadata"]).read_text(encoding="utf-8")
            )
            measured = first_metadata["camera"]["measured_camera_info"]
            sample_poses = []
            for row in records[: min(100, len(records))]:
                item = json.loads((batch_dir / row["paths"]["metadata"]).read_text(encoding="utf-8"))
                sample_poses.append({
                    "sample_id": row["sample_id"],
                    "body_position_m": item["camera"]["body_pose_world"]["position_m"],
                    "sensor_position_m": item["camera"]["sensor_pose_world"]["position_m"],
                    "yaw_rad": item["camera"]["sensor_pose_world"]["rpy_rad"][2],
                    "roll_rad": 0.0,
                    "pitch_rad": 0.0,
                })
            atomic_write_json(batch_dir / "camera_contract.json", _camera_contract(config, measured, sample_poses))
        progress["status"] = (
            "SHARD_CAPTURE_COMPLETE_PENDING_MERGE"
            if is_shard
            else (
                "AWAITING_STAGE1_VALIDATION"
                if count == 30
                else "CAPTURE_COMPLETE_PENDING_FINAL_VALIDATION"
            )
        )
        progress["accepted_count"] = len(records)
        progress["protected_after"] = protected_after
        progress["updated_utc"] = utc_now()
        atomic_write_json(progress_path, progress)
        return batch_dir
    except BaseException as error:
        progress["status"] = "INTERRUPTED" if isinstance(error, KeyboardInterrupt) else progress.get("status", "FAILED")
        if progress["status"] not in {"FAILED_MAX_RETRIES", "INTERRUPTED"}:
            progress["status"] = "FAILED_PRESERVED"
        progress["last_error"] = f"{type(error).__name__}: {error}"
        progress["updated_utc"] = utc_now()
        atomic_write_json(progress_path, progress)
        raise
    finally:
        shutil.rmtree(runtime_root, ignore_errors=True)
        fcntl.flock(operation_lock.fileno(), fcntl.LOCK_UN)
        operation_lock.close()


__all__ = ["capture_batch", "build_requirement_schedule", "FORMAL_COUNT"]
