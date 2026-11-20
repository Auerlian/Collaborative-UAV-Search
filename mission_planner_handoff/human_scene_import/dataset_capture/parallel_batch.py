#!/usr/bin/env python3
"""Plan, run, and transactionally merge isolated Gazebo capture shards.

The sequential batch must be stopped before ``plan``.  Each worker owns a
contiguous, non-overlapping slice of the canonical 2,500-requirement schedule,
writes only below ``.parallel/shards``, and uses a locked shared registry to
reject cross-worker duplicate views.  ``merge`` verifies the complete union
before it appends any artifacts to the main capture journal.
"""

from __future__ import annotations

from collections import Counter
from pathlib import Path
from typing import Any, Iterable, Sequence
import argparse
import fcntl
import hashlib
import json
import math
import os
import re
import shlex
import shutil
import sys
import tempfile

from batch_capture import (
    FORMAL_COUNT,
    _disk_evidence,
    _hamming_hex,
    _protected_hashes,
    _read_jsonl,
    _verify_manifest,
    build_requirement_schedule,
    capture_batch,
)
from common import atomic_write_json, atomic_write_text, load_config, sha256_file, utc_now


class ParallelBatchError(RuntimeError):
    pass


def _canonical_hash(value: Any) -> str:
    payload = json.dumps(
        value, ensure_ascii=False, sort_keys=True, separators=(",", ":")
    ).encode("utf-8")
    return hashlib.sha256(payload).hexdigest()


def partition_ranges(frontier: int, stop: int, workers: int) -> list[dict[str, int | str]]:
    if not 0 <= frontier < stop <= FORMAL_COUNT:
        raise ParallelBatchError(f"Invalid capture frontier/range: {frontier}..{stop}")
    if workers < 2 or workers > 4:
        raise ParallelBatchError("Parallel capture requires 2..4 workers")
    remaining = stop - frontier
    workers = min(workers, remaining)
    base, extra = divmod(remaining, workers)
    result: list[dict[str, int | str]] = []
    cursor = frontier
    for index in range(workers):
        count = base + int(index < extra)
        result.append(
            {
                "shard_id": f"shard_{index + 1:02d}",
                "schedule_start": cursor,
                "count": count,
                "schedule_stop_exclusive": cursor + count,
            }
        )
        cursor += count
    assert cursor == stop
    return result


def _load_json(path: Path) -> dict[str, Any]:
    try:
        value = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, UnicodeError, json.JSONDecodeError) as error:
        raise ParallelBatchError(f"Cannot read {path}: {error}") from error
    if not isinstance(value, dict):
        raise ParallelBatchError(f"Expected JSON object at {path}")
    return value


def _plan_payload(plan: dict[str, Any]) -> dict[str, Any]:
    return {key: value for key, value in plan.items() if key != "plan_sha256"}


def _verify_plan(plan: dict[str, Any]) -> None:
    if plan.get("schema_version") != "1.0":
        raise ParallelBatchError("Unsupported parallel plan schema")
    if plan.get("plan_sha256") != _canonical_hash(_plan_payload(plan)):
        raise ParallelBatchError("Parallel plan hash mismatch")


def _pose_key(metadata: dict[str, Any]) -> list[Any]:
    body = metadata["camera"]["body_pose_world"]
    position = [float(value) for value in body["position_m"]]
    yaw = float(body["rpy_rad"][2])
    return [
        str(metadata["capture_room"]),
        round(position[0] * 50),
        round(position[1] * 50),
        round(position[2] * 50),
        round(yaw * 180.0 / math.pi * 2),
    ]


def _entry_from_metadata(
    sample_id: str,
    metadata: dict[str, Any],
    *,
    shard_id: str,
    status: str,
    metadata_sha256: str,
) -> dict[str, Any]:
    dedupe = metadata["deduplication"]
    body = metadata["camera"]["body_pose_world"]
    return {
        "sample_id": sample_id,
        "requirement_id": metadata["requirement"]["requirement_id"],
        "shard_id": shard_id,
        "status": status,
        "pixel_sha256": str(dedupe["rgb_pixel_sha256"]),
        "dhash64": str(dedupe["dhash64"]),
        "signature": list(dedupe["visible_identity_signature"]),
        "body_pose": [
            *[float(value) for value in body["position_m"]],
            float(body["rpy_rad"][2]),
        ],
        "target": metadata.get("target", {}).get("human_id"),
        "capture_room": str(metadata["capture_room"]),
        "pose_occupancy_key": _pose_key(metadata),
        "metadata_sha256": metadata_sha256,
        "committed_utc": utc_now(),
    }


def _validate_logical_record(
    record: dict[str, Any],
    metadata: dict[str, Any],
    schedule: Sequence[dict[str, Any]],
    logical_run_name: str,
) -> None:
    sid = str(record.get("sample_id", ""))
    try:
        index = int(sid)
        expected_requirement = schedule[index - 1]
    except (ValueError, IndexError) as error:
        raise ParallelBatchError(f"Invalid canonical sample ID {sid!r}") from error
    expected_paths = {
        "image": f".capture/images/{sid}.png",
        "label": f".capture/labels/{sid}.txt",
        "instance_mask": f".capture/instance_masks/{sid}.png",
        "overlay": f".capture/overlays/{sid}.png",
        "metadata": f".capture/metadata/{sid}.json",
    }
    if record.get("paths") != expected_paths or metadata.get("paths") != expected_paths:
        raise ParallelBatchError(f"{sid} contains noncanonical artifact paths")
    if metadata.get("sample_id") != sid or metadata.get("run_id") != logical_run_name:
        raise ParallelBatchError(f"{sid} logical identity mismatch")
    if metadata.get("requirement") != expected_requirement:
        raise ParallelBatchError(f"{sid} requirement differs from the canonical schedule")
    if (
        record.get("primary_goal") != expected_requirement["primary_goal"]
        or metadata.get("primary_goal") != expected_requirement["primary_goal"]
        or record.get("split") != expected_requirement["split"]
        or metadata.get("split") != expected_requirement["split"]
        or record.get("capture_room") != metadata.get("capture_room")
        or record.get("capture_session_id")
        != metadata.get("simulation", {}).get("capture_session_id")
    ):
        raise ParallelBatchError(f"{sid} manifest/metadata fields disagree")


def _dedupe_errors(entries: Iterable[dict[str, Any]]) -> list[str]:
    """Apply both capture and finalizer duplicate predicates globally."""

    rows = sorted(entries, key=lambda row: str(row["sample_id"]))
    errors: list[str] = []
    pixels: dict[str, str] = {}
    poses: dict[tuple[Any, ...], str] = {}
    for row in rows:
        sid = str(row["sample_id"])
        pixel = str(row["pixel_sha256"])
        if pixel in pixels:
            errors.append(f"exact decoded RGB duplicate: {pixels[pixel]} / {sid}")
        pixels[pixel] = sid
        pose = tuple(row["pose_occupancy_key"])
        if pose in poses:
            errors.append(f"coarse viewpoint duplicate: {poses[pose]} / {sid}")
        poses[pose] = sid
    by_room: dict[str, list[dict[str, Any]]] = {}
    for row in rows:
        by_room.setdefault(str(row["capture_room"]), []).append(row)
    for room_rows in by_room.values():
        for index, left in enumerate(room_rows):
            for right in room_rows[index + 1 :]:
                if tuple(left["signature"]) != tuple(right["signature"]):
                    continue
                right_target = right.get("target")
                if right_target and left.get("target") not in (None, right_target):
                    continue
                hamming = _hamming_hex(str(left["dhash64"]), str(right["dhash64"]))
                translation = math.dist(left["body_pose"][:3], right["body_pose"][:3])
                yaw = abs(
                    math.atan2(
                        math.sin(float(right["body_pose"][3]) - float(left["body_pose"][3])),
                        math.cos(float(right["body_pose"][3]) - float(left["body_pose"][3])),
                    )
                )
                # These are the fixed thresholds in the preserved config.
                if hamming <= 4 and translation <= 0.25 and yaw <= math.radians(3.0):
                    errors.append(
                        f"perceptual/pose near duplicate: {left['sample_id']} / "
                        f"{right['sample_id']} (dHash={hamming})"
                    )
    return errors


def _code_hashes() -> dict[str, str]:
    root = Path(__file__).resolve().parent
    names = (
        "parallel_batch.py",
        "batch_capture.py",
        "batch_sampler.py",
        "camera_pose_sampler.py",
        "capture.py",
        "annotation_exporter.py",
        "prepare_capture_world.py",
        "common.py",
    )
    return {name: sha256_file(root / name) for name in names}


def _stable_derivation_contract(value: dict[str, Any]) -> dict[str, Any]:
    """Discard only runtime-path/time fields from a prepared-world audit."""

    keys = (
        "source_scene_root", "source_world", "source_world_sha256",
        "package_verification", "human_label_count", "label_range",
        "background_label", "camera_rig_added",
        "furniture_staticized_in_runtime_copy", "furniture_staticized_count",
        "furniture_instances_staticized_in_runtime_copy",
        "source_world_unchanged", "source_world_hash_after",
    )
    return {key: value.get(key) for key in keys if key in value}


def _create_plan_unlocked(batch_dir: Path, config_path: Path, workers: int) -> Path:
    batch_dir = batch_dir.resolve()
    config_path = config_path.resolve()
    if not re.fullmatch(r"batch_\d{8}_\d{6}", batch_dir.name):
        raise ParallelBatchError(f"Unsafe batch directory name: {batch_dir.name}")
    progress = _load_json(batch_dir / ".state" / "progress.json")
    if progress.get("status") in {"CAPTURING", "PREPARING_RUNTIME", "RESUMING"}:
        raise ParallelBatchError("Sequential capture is still active; stop it at a commit boundary first")
    if int(progress.get("seed", -1)) != 20261114:
        raise ParallelBatchError("Unexpected batch seed")
    if sha256_file(config_path) != progress.get("config_sha256"):
        raise ParallelBatchError("Config differs from the frozen sequential batch")
    manifest_path = batch_dir / "manifest.jsonl"
    baseline = _read_jsonl(manifest_path)
    _verify_manifest(baseline, batch_dir)
    frontier = len(baseline)
    if frontier < 30 or not (batch_dir / ".state" / "gate_30_pass.json").is_file():
        raise ParallelBatchError("The approved 30-frame gate is absent")
    if frontier >= FORMAL_COUNT:
        raise ParallelBatchError("Batch already contains 2,500 committed samples")
    manifest_hash = sha256_file(manifest_path)
    if progress.get("last_manifest_sha256") != manifest_hash:
        raise ParallelBatchError("Progress and baseline manifest hashes differ")
    parallel_root = batch_dir / ".parallel"
    plan_path = parallel_root / "plan.json"
    if parallel_root.exists():
        raise ParallelBatchError(f"Parallel state already exists: {parallel_root}")
    schedule = build_requirement_schedule(FORMAL_COUNT)
    entries: dict[str, dict[str, Any]] = {}
    for row in baseline:
        sid = str(row["sample_id"])
        metadata = _load_json(batch_dir / str(row["paths"]["metadata"]))
        _validate_logical_record(row, metadata, schedule, batch_dir.name)
        entries[sid] = _entry_from_metadata(
            sid,
            metadata,
            shard_id="baseline",
            status="committed",
            metadata_sha256=str(row["hashes"]["metadata_sha256"]),
        )
    errors = _dedupe_errors(entries.values())
    if errors:
        raise ParallelBatchError(f"Frozen baseline violates global dedupe: {errors[:5]}")
    config = load_config(config_path)
    protected_now = _protected_hashes(config, batch_dir.parent)
    if protected_now != progress.get("protected_before"):
        raise ParallelBatchError("Protected inputs changed before parallel planning")
    ranges = partition_ranges(frontier, FORMAL_COUNT, workers)
    staging_root = batch_dir / f".parallel.creating_{os.getpid()}"
    staging_root.mkdir(parents=True, exist_ok=False)
    (staging_root / "shards").mkdir()
    plan: dict[str, Any] = {
        "schema_version": "1.0",
        "status": "ACTIVE",
        "created_utc": utc_now(),
        "logical_run_name": batch_dir.name,
        "batch_dir": str(batch_dir),
        "config_path": str(config_path),
        "config_sha256": sha256_file(config_path),
        "seed": int(progress["seed"]),
        "baseline_count": frontier,
        "baseline_manifest_sha256": manifest_hash,
        "formal_count": FORMAL_COUNT,
        "worker_count": len(ranges),
        "schedule_sha256": _canonical_hash(schedule),
        "protected_hashes": protected_now,
        "code_sha256": _code_hashes(),
        "baseline_progress_counters": {
            "render_attempt_count": int(progress.get("render_attempt_count", 0)),
            "geometry_rejection_count": int(progress.get("geometry_rejection_count", 0)),
            "capture_session_count": int(progress.get("capture_session_count", 0)),
        },
        "shards": ranges,
    }
    plan["plan_sha256"] = _canonical_hash(_plan_payload(plan))
    registry = {
        "schema_version": "1.0",
        "created_utc": utc_now(),
        "updated_utc": utc_now(),
        "logical_run_name": batch_dir.name,
        "baseline_manifest_sha256": manifest_hash,
        "entries": entries,
    }
    atomic_write_json(staging_root / "global_dedupe_registry.json", registry)
    shutil.copyfile(manifest_path, staging_root / "baseline_manifest.jsonl")
    baseline_failures = batch_dir / ".state" / "failed_attempts.jsonl"
    atomic_write_text(
        staging_root / "baseline_failed_attempts.jsonl",
        baseline_failures.read_text(encoding="utf-8") if baseline_failures.exists() else "",
    )
    commands = [
        f"python3 {shlex.quote(str(Path(__file__).resolve()))} worker "
        f"--batch-dir {shlex.quote(str(batch_dir))} --shard-id {item['shard_id']}"
        for item in ranges
    ]
    atomic_write_text(staging_root / "worker_commands.txt", "\n".join(commands) + "\n")
    atomic_write_json(staging_root / "plan.json", plan)
    os.replace(staging_root, parallel_root)
    return plan_path


def create_plan(batch_dir: Path, config_path: Path, workers: int) -> Path:
    """Freeze a sequential frontier while excluding a new resume process."""

    batch_dir = batch_dir.resolve()
    lock_path = batch_dir.parent / f".{batch_dir.name}.capture.lock"
    lock_handle = lock_path.open("a+")
    try:
        fcntl.flock(lock_handle.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError as error:
        lock_handle.close()
        raise ParallelBatchError("Sequential capture still owns the batch operation lock") from error
    try:
        return _create_plan_unlocked(batch_dir, config_path, workers)
    finally:
        fcntl.flock(lock_handle.fileno(), fcntl.LOCK_UN)
        lock_handle.close()


def run_worker(batch_dir: Path, shard_id: str, resume: bool) -> Path:
    batch_dir = batch_dir.resolve()
    plan = _load_json(batch_dir / ".parallel" / "plan.json")
    _verify_plan(plan)
    if plan.get("status") not in {"ACTIVE", "READY_TO_MERGE"}:
        raise ParallelBatchError(f"Plan status does not allow workers: {plan.get('status')}")
    shard = next((row for row in plan["shards"] if row["shard_id"] == shard_id), None)
    if shard is None:
        raise ParallelBatchError(f"Unknown shard: {shard_id}")
    if _canonical_hash(build_requirement_schedule(FORMAL_COUNT)) != plan["schedule_sha256"]:
        raise ParallelBatchError("Canonical requirement schedule changed")
    if _code_hashes() != plan["code_sha256"]:
        raise ParallelBatchError("Capture implementation changed after parallel planning")
    if sha256_file(Path(plan["config_path"])) != plan["config_sha256"]:
        raise ParallelBatchError("Capture configuration changed after parallel planning")
    shard_dir = batch_dir / ".parallel" / "shards" / shard_id
    return capture_batch(
        Path(plan["config_path"]),
        batch_dir.parent,
        batch_dir.name,
        int(plan["seed"]),
        int(shard["count"]),
        resume=resume,
        schedule_start=int(shard["schedule_start"]),
        batch_dir_override=shard_dir,
        logical_run_name=batch_dir.name,
        baseline_batch_dir=batch_dir,
        baseline_count=int(plan["baseline_count"]),
        baseline_manifest_sha256=str(plan["baseline_manifest_sha256"]),
        shard_id=shard_id,
        global_dedupe_registry=batch_dir / ".parallel" / "global_dedupe_registry.json",
    )


def _copy_exclusive_verified(source: Path, destination: Path, expected_sha: str) -> None:
    if sha256_file(source) != expected_sha:
        raise ParallelBatchError(f"Source artifact hash mismatch: {source}")
    destination.parent.mkdir(parents=True, exist_ok=True)
    if destination.exists():
        if sha256_file(destination) != expected_sha:
            raise ParallelBatchError(f"Conflicting merge destination: {destination}")
        return
    try:
        os.link(source, destination)
    except FileExistsError:
        if sha256_file(destination) != expected_sha:
            raise ParallelBatchError(f"Conflicting merge destination: {destination}")
    except OSError:
        descriptor, temporary_name = tempfile.mkstemp(
            prefix=f".{destination.name}.merge_", dir=destination.parent
        )
        temporary = Path(temporary_name)
        try:
            with os.fdopen(descriptor, "wb") as outgoing, source.open("rb") as incoming:
                shutil.copyfileobj(incoming, outgoing, 1024 * 1024)
                outgoing.flush()
                os.fsync(outgoing.fileno())
            if sha256_file(temporary) != expected_sha:
                raise ParallelBatchError(f"Temporary merge copy hash mismatch: {temporary}")
            try:
                os.link(temporary, destination)
            except FileExistsError:
                if sha256_file(destination) != expected_sha:
                    raise ParallelBatchError(f"Conflicting merge destination: {destination}")
        finally:
            temporary.unlink(missing_ok=True)
    if sha256_file(destination) != expected_sha:
        raise ParallelBatchError(f"Merged artifact hash mismatch: {destination}")


def _validated_union(
    batch_dir: Path, plan: dict[str, Any]
) -> tuple[
    list[dict[str, Any]],
    list[tuple[Path, dict[str, Any]]],
    list[dict[str, Any]],
    list[dict[str, Any]],
]:
    frozen_manifest = batch_dir / ".parallel" / "baseline_manifest.jsonl"
    baseline = _read_jsonl(frozen_manifest)
    if len(baseline) != int(plan["baseline_count"]):
        raise ParallelBatchError("Frozen baseline manifest count is invalid")
    if sha256_file(frozen_manifest) != plan["baseline_manifest_sha256"]:
        raise ParallelBatchError("Frozen baseline manifest hash changed")
    _verify_manifest(baseline, batch_dir)
    current_main = _read_jsonl(batch_dir / "manifest.jsonl")
    if len(current_main) == len(baseline):
        if sha256_file(batch_dir / "manifest.jsonl") != plan["baseline_manifest_sha256"]:
            raise ParallelBatchError("Frozen main manifest changed")
    elif len(current_main) != FORMAL_COUNT:
        raise ParallelBatchError("Main manifest is neither the frontier nor a completed merge")
    schedule = build_requirement_schedule(FORMAL_COUNT)
    sources: list[tuple[Path, dict[str, Any]]] = [(batch_dir, row) for row in baseline]
    all_entries: list[dict[str, Any]] = []
    for row in baseline:
        sid = str(row["sample_id"])
        metadata = _load_json(batch_dir / str(row["paths"]["metadata"]))
        all_entries.append(
            _entry_from_metadata(
                sid, metadata, shard_id="baseline", status="committed",
                metadata_sha256=str(row["hashes"]["metadata_sha256"]),
            )
        )
    main_id_map_hash = sha256_file(batch_dir / "id_map.csv")
    main_derivation = _load_json(batch_dir / "world_derivation.json")
    shard_progresses: list[dict[str, Any]] = []
    for shard in plan["shards"]:
        shard_id = str(shard["shard_id"])
        shard_dir = batch_dir / ".parallel" / "shards" / shard_id
        progress = _load_json(shard_dir / ".state" / "progress.json")
        shard_progresses.append(progress)
        if progress.get("status") != "SHARD_CAPTURE_COMPLETE_PENDING_MERGE":
            raise ParallelBatchError(f"{shard_id} is incomplete: {progress.get('status')}")
        if progress.get("config_sha256") != plan["config_sha256"]:
            raise ParallelBatchError(f"{shard_id} config hash differs from the plan")
        if sha256_file(shard_dir / "config_snapshot.yaml") != plan["config_sha256"]:
            raise ParallelBatchError(f"{shard_id} config snapshot differs from the plan")
        if int(progress.get("schedule_start", -1)) != int(shard["schedule_start"]):
            raise ParallelBatchError(f"{shard_id} schedule start mismatch")
        if int(progress.get("accepted_count", -1)) != int(shard["count"]):
            raise ParallelBatchError(f"{shard_id} accepted count mismatch")
        records = _read_jsonl(shard_dir / "manifest.jsonl")
        _verify_manifest(records, shard_dir, int(shard["schedule_start"]))
        if sha256_file(shard_dir / "id_map.csv") != main_id_map_hash:
            raise ParallelBatchError(f"{shard_id} ID map differs from the main batch")
        derivation = _load_json(shard_dir / "world_derivation.json")
        if _stable_derivation_contract(derivation) != _stable_derivation_contract(main_derivation):
            raise ParallelBatchError(f"{shard_id} stable world derivation contract differs")
        for record in records:
            sid = str(record["sample_id"])
            index = int(sid)
            metadata = _load_json(shard_dir / str(record["paths"]["metadata"]))
            expected_requirement = schedule[index - 1]
            _validate_logical_record(record, metadata, schedule, batch_dir.name)
            expected_paths = {
                "image": f".capture/images/{sid}.png",
                "label": f".capture/labels/{sid}.txt",
                "instance_mask": f".capture/instance_masks/{sid}.png",
                "overlay": f".capture/overlays/{sid}.png",
                "metadata": f".capture/metadata/{sid}.json",
            }
            if record.get("paths") != expected_paths or metadata.get("paths") != expected_paths:
                raise ParallelBatchError(f"{shard_id}/{sid} contains noncanonical artifact paths")
            if metadata.get("sample_id") != sid or metadata.get("run_id") != batch_dir.name:
                raise ParallelBatchError(f"{shard_id}/{sid} logical identity mismatch")
            if metadata.get("requirement") != expected_requirement:
                raise ParallelBatchError(f"{shard_id}/{sid} requirement differs from canonical schedule")
            if metadata.get("primary_goal") != expected_requirement["primary_goal"]:
                raise ParallelBatchError(f"{shard_id}/{sid} primary goal mismatch")
            if metadata.get("split") != expected_requirement["split"]:
                raise ParallelBatchError(f"{shard_id}/{sid} split mismatch")
            if (
                record.get("primary_goal") != metadata.get("primary_goal")
                or record.get("split") != metadata.get("split")
                or record.get("capture_room") != metadata.get("capture_room")
                or record.get("capture_session_id")
                != metadata.get("simulation", {}).get("capture_session_id")
            ):
                raise ParallelBatchError(f"{shard_id}/{sid} manifest/metadata fields disagree")
            if metadata.get("attempt", {}).get("parallel_shard_id") != shard_id:
                raise ParallelBatchError(f"{shard_id}/{sid} shard provenance is missing")
            sources.append((shard_dir, record))
            all_entries.append(
                _entry_from_metadata(
                    sid, metadata, shard_id=shard_id, status="committed",
                    metadata_sha256=str(record["hashes"]["metadata_sha256"]),
                )
            )
    sources.sort(key=lambda item: int(item[1]["sample_id"]))
    expected_ids = [f"{index:06d}" for index in range(1, FORMAL_COUNT + 1)]
    actual_ids = [str(item[1]["sample_id"]) for item in sources]
    if actual_ids != expected_ids:
        raise ParallelBatchError("Shard union is not exactly the canonical 000001..002500 range")
    if len(current_main) == FORMAL_COUNT and current_main != [row for _, row in sources]:
        raise ParallelBatchError("Existing completed main manifest differs from the shard union")
    errors = _dedupe_errors(all_entries)
    if errors:
        raise ParallelBatchError(f"Global duplicate validation failed: {errors[:10]}")
    goal_counts = Counter(schedule[int(row["sample_id"]) - 1]["primary_goal"] for _, row in sources)
    if sum(goal_counts.values()) != FORMAL_COUNT:
        raise ParallelBatchError("Canonical quota count mismatch")
    return [row for _, row in sources], sources, shard_progresses, all_entries


def merge(batch_dir: Path) -> Path:
    batch_dir = batch_dir.resolve()
    parallel_root = batch_dir / ".parallel"
    lock_path = parallel_root / "merge.lock"
    lock_handle = lock_path.open("a+")
    try:
        fcntl.flock(lock_handle.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError as error:
        lock_handle.close()
        raise ParallelBatchError("Another merge is already running") from error
    try:
        plan_path = parallel_root / "plan.json"
        plan = _load_json(plan_path)
        _verify_plan(plan)
        if plan.get("status") not in {"ACTIVE", "READY_TO_MERGE", "MERGING"}:
            raise ParallelBatchError(f"Plan cannot be merged from status {plan.get('status')}")
        if _code_hashes() != plan["code_sha256"]:
            raise ParallelBatchError("Capture implementation changed after planning")
        if sha256_file(Path(plan["config_path"])) != plan["config_sha256"]:
            raise ParallelBatchError("Capture configuration changed after planning")
        config = load_config(Path(plan["config_path"]))
        protected_after = _protected_hashes(config, batch_dir.parent)
        if protected_after != plan["protected_hashes"]:
            raise ParallelBatchError("Protected sources changed during parallel capture")
        records, sources, progresses, union_entries = _validated_union(batch_dir, plan)
        registry_path = parallel_root / "global_dedupe_registry.json"
        registry = _load_json(registry_path)
        registry_entries = registry.get("entries", {})
        if set(registry_entries) != {row["sample_id"] for row in records}:
            raise ParallelBatchError("Global dedupe registry coverage differs from the shard union")
        metadata_hashes = {
            str(row["sample_id"]): str(row["hashes"]["metadata_sha256"])
            for row in records
        }
        for sid, row in registry_entries.items():
            if row.get("status") != "committed":
                raise ParallelBatchError(f"Registry entry {sid} is not committed")
            if row.get("metadata_sha256") != metadata_hashes[sid]:
                raise ParallelBatchError(f"Registry metadata hash mismatch for {sid}")
        expected_registry = {str(row["sample_id"]): row for row in union_entries}
        for sid, expected in expected_registry.items():
            actual = registry_entries[sid]
            for key in (
                "requirement_id", "pixel_sha256", "dhash64", "signature",
                "body_pose", "target", "capture_room", "pose_occupancy_key",
            ):
                if actual.get(key) != expected.get(key):
                    raise ParallelBatchError(f"Registry field {key} differs for {sid}")
            if str(actual.get("shard_id")) != str(expected["shard_id"]):
                raise ParallelBatchError(f"Registry shard owner differs for {sid}")
        registry["updated_utc"] = utc_now()

        plan["status"] = "MERGING"
        plan["merge_started_utc"] = plan.get("merge_started_utc", utc_now())
        plan["updated_utc"] = utc_now()
        plan["plan_sha256"] = _canonical_hash(_plan_payload(plan))
        atomic_write_json(plan_path, plan)

        for source_root, record in sources[int(plan["baseline_count"]) :]:
            for hash_key, path_key in (
                ("image_sha256", "image"),
                ("label_sha256", "label"),
                ("mask_sha256", "instance_mask"),
                ("overlay_sha256", "overlay"),
                ("metadata_sha256", "metadata"),
            ):
                relative = Path(str(record["paths"][path_key]))
                _copy_exclusive_verified(
                    source_root / relative,
                    batch_dir / relative,
                    str(record["hashes"][hash_key]),
                )

        manifest_text = "".join(
            json.dumps(row, ensure_ascii=False, separators=(",", ":")) + "\n"
            for row in records
        )
        atomic_write_text(batch_dir / "manifest.jsonl", manifest_text)
        manifest_hash = sha256_file(batch_dir / "manifest.jsonl")

        failure_lines = (parallel_root / "baseline_failed_attempts.jsonl").read_text(
            encoding="utf-8"
        ).splitlines()
        merged_failures = [line for line in failure_lines if line.strip()]
        for shard in plan["shards"]:
            path = parallel_root / "shards" / str(shard["shard_id"]) / ".state" / "failed_attempts.jsonl"
            if not path.exists():
                continue
            for line in path.read_text(encoding="utf-8").splitlines():
                if not line.strip():
                    continue
                row = json.loads(line)
                row.setdefault("parallel_shard_id", shard["shard_id"])
                merged_failures.append(json.dumps(row, ensure_ascii=False, separators=(",", ":")))
        atomic_write_text(
            batch_dir / ".state" / "failed_attempts.jsonl",
            "\n".join(merged_failures) + ("\n" if merged_failures else ""),
        )
        atomic_write_json(registry_path, registry)
        atomic_write_json(
            batch_dir / "evidence" / "source_integrity.json",
            {
                "status": "PASS",
                "before": plan["protected_hashes"],
                "after": protected_after,
                "all_unchanged": True,
                "parallel_plan_sha256": plan["plan_sha256"],
            },
        )
        minimum = int(config["batch"]["minimum_free_disk_bytes"])
        disk = _disk_evidence(batch_dir.parent, minimum)
        with (batch_dir / "evidence" / "disk_checks.jsonl").open("a", encoding="utf-8") as handle:
            handle.write(json.dumps(disk, ensure_ascii=False, separators=(",", ":")) + "\n")
            handle.flush()
            os.fsync(handle.fileno())

        progress = _load_json(batch_dir / ".state" / "progress.json")
        baseline_counters = plan["baseline_progress_counters"]
        base_render = int(baseline_counters["render_attempt_count"])
        base_geometry = int(baseline_counters["geometry_rejection_count"])
        base_sessions = int(baseline_counters["capture_session_count"])
        progress.update(
            {
                "updated_utc": utc_now(),
                "requested_count": FORMAL_COUNT,
                "formal_target_count": FORMAL_COUNT,
                "accepted_count": FORMAL_COUNT,
                "current_requirement_attempt": 0,
                "last_committed_sample_id": f"{FORMAL_COUNT:06d}",
                "last_manifest_sha256": manifest_hash,
                "status": "CAPTURE_COMPLETE_PENDING_FINAL_VALIDATION",
                "protected_after": protected_after,
                "render_attempt_count": base_render + sum(
                    int(row.get("render_attempt_count", 0)) for row in progresses
                ),
                "geometry_rejection_count": base_geometry + sum(
                    int(row.get("geometry_rejection_count", 0)) for row in progresses
                ),
                "capture_session_count": base_sessions + sum(
                    int(row.get("capture_session_count", 0)) for row in progresses
                ),
                "parallel_capture": {
                    "worker_count": len(plan["shards"]),
                    "baseline_count": int(plan["baseline_count"]),
                    "plan_path": ".parallel/plan.json",
                    "global_dedupe_registry": ".parallel/global_dedupe_registry.json",
                    "render_attempt_count": sum(int(row.get("render_attempt_count", 0)) for row in progresses),
                    "geometry_rejection_count": sum(int(row.get("geometry_rejection_count", 0)) for row in progresses),
                },
            }
        )
        progress.pop("last_error", None)
        progress.pop("failed_requirement", None)
        atomic_write_json(batch_dir / ".state" / "progress.json", progress)
        plan["status"] = "MERGED"
        plan["merged_utc"] = utc_now()
        plan["merged_manifest_sha256"] = manifest_hash
        plan["plan_sha256"] = _canonical_hash(_plan_payload(plan))
        atomic_write_json(plan_path, plan)
        return batch_dir
    finally:
        fcntl.flock(lock_handle.fileno(), fcntl.LOCK_UN)
        lock_handle.close()


def self_test() -> None:
    assert partition_ranges(10, 20, 3) == [
        {"shard_id": "shard_01", "schedule_start": 10, "count": 4, "schedule_stop_exclusive": 14},
        {"shard_id": "shard_02", "schedule_start": 14, "count": 3, "schedule_stop_exclusive": 17},
        {"shard_id": "shard_03", "schedule_start": 17, "count": 3, "schedule_stop_exclusive": 20},
    ]
    base = {
        "sample_id": "000001", "pixel_sha256": "a" * 64, "dhash64": "0" * 16,
        "signature": ["human_1"], "body_pose": [0.0, 0.0, 1.0, 0.0],
        "target": "human_1", "capture_room": "room_0",
        "pose_occupancy_key": ["room_0", 0, 0, 50, 0],
    }
    distinct = {
        **base, "sample_id": "000002", "pixel_sha256": "b" * 64,
        "dhash64": "f" * 16, "body_pose": [1.0, 0.0, 1.0, 0.0],
        "pose_occupancy_key": ["room_0", 50, 0, 50, 0],
    }
    assert not _dedupe_errors([base, distinct])
    assert _dedupe_errors([base, {**base, "sample_id": "000003"}])
    assert sum(int(row["count"]) for row in partition_ranges(258, FORMAL_COUNT, 3)) == FORMAL_COUNT - 258


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)
    plan_parser = sub.add_parser("plan")
    plan_parser.add_argument("--batch-dir", type=Path, required=True)
    plan_parser.add_argument("--config", type=Path, required=True)
    plan_parser.add_argument("--workers", type=int, default=3)
    worker_parser = sub.add_parser("worker")
    worker_parser.add_argument("--batch-dir", type=Path, required=True)
    worker_parser.add_argument("--shard-id", required=True)
    worker_parser.add_argument("--resume", action="store_true")
    merge_parser = sub.add_parser("merge")
    merge_parser.add_argument("--batch-dir", type=Path, required=True)
    sub.add_parser("self-test")
    args = parser.parse_args(argv)
    try:
        if args.command == "plan":
            result = create_plan(args.batch_dir, args.config, args.workers)
            print(f"PARALLEL PLAN PASS: {result}")
        elif args.command == "worker":
            result = run_worker(args.batch_dir, args.shard_id, args.resume)
            print(f"PARALLEL WORKER PASS: {result}")
        elif args.command == "merge":
            result = merge(args.batch_dir)
            print(f"PARALLEL MERGE PASS: {result}")
        else:
            self_test()
            print("PARALLEL BATCH SELF-TEST PASS")
        return 0
    except (OSError, ValueError, ParallelBatchError) as error:
        print(f"PARALLEL BATCH FAIL: {type(error).__name__}: {error}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
