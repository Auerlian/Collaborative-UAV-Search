#!/usr/bin/env python3
"""Pure-file tests for the parallel batch transaction helpers (no Gazebo)."""

from __future__ import annotations

from pathlib import Path
import json
import tempfile
import unittest

import numpy as np

from batch_capture import (
    CaptureError,
    _claim_global_dedupe,
    _commit_global_dedupe,
    _read_manifest_with_tail_recovery,
    _verify_manifest,
)
from common import atomic_write_json, sha256_file
from parallel_batch import (
    _copy_exclusive_verified,
    _dedupe_errors,
    _stable_derivation_contract,
    partition_ranges,
)


CONFIG = {
    "batch": {
        "near_duplicate_dhash_max_distance": 4,
        "near_duplicate_pose_distance_m": 0.25,
        "near_duplicate_yaw_distance_deg": 3.0,
    }
}


def candidate(x: float, room: str = "room_0") -> dict:
    return {
        "body_pose": [x, 0.0, 1.0, 0.0],
        "capture_room": room,
        "target_human_id": "human_1",
        "goal": {"target_human_id": "human_1"},
    }


class ParallelBatchTests(unittest.TestCase):
    def test_ranges_cover_without_overlap(self) -> None:
        ranges = partition_ranges(258, 2500, 3)
        indices = [
            index
            for row in ranges
            for index in range(
                int(row["schedule_start"]) + 1,
                int(row["schedule_stop_exclusive"]) + 1,
            )
        ]
        self.assertEqual(indices, list(range(259, 2501)))

    def test_locked_global_claim_rejects_cross_worker_duplicate(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            registry = Path(temporary) / "registry.json"
            atomic_write_json(
                registry,
                {"schema_version": "1.0", "entries": {}, "updated_utc": "test"},
            )
            first = np.zeros((32, 32, 3), dtype=np.uint8)
            reason, evidence, token = _claim_global_dedupe(
                registry,
                "000101",
                {"requirement_id": "r000101"},
                "shard_01",
                first,
                candidate(0.0),
                [{"human_id": "human_1"}],
                CONFIG,
            )
            self.assertIsNone(reason)
            self.assertIsNotNone(token)
            self.assertEqual(len(evidence["rgb_pixel_sha256"]), 64)
            reason, _, duplicate_token = _claim_global_dedupe(
                registry,
                "000201",
                {"requirement_id": "r000201"},
                "shard_02",
                first.copy(),
                candidate(1.0),
                [{"human_id": "human_1"}],
                CONFIG,
            )
            self.assertIn("exact decoded-pixel duplicate", str(reason))
            self.assertIsNone(duplicate_token)
            _commit_global_dedupe(
                registry, "000101", "shard_01", str(token), "a" * 64
            )
            saved = json.loads(registry.read_text(encoding="utf-8"))
            self.assertEqual(saved["entries"]["000101"]["status"], "committed")
            with self.assertRaises(CaptureError):
                _claim_global_dedupe(
                    registry,
                    "000101",
                    {"requirement_id": "r000101"},
                    "shard_01",
                    first,
                    candidate(0.0),
                    [{"human_id": "human_1"}],
                    CONFIG,
                )

    def test_sparse_shard_manifest_and_exclusive_copy(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            paths = {}
            hashes = {}
            for key, folder, suffix in (
                ("image", "images", ".png"),
                ("label", "labels", ".txt"),
                ("instance_mask", "instance_masks", ".png"),
                ("overlay", "overlays", ".png"),
                ("metadata", "metadata", ".json"),
            ):
                path = root / ".capture" / folder / f"000501{suffix}"
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_bytes(f"{key}-payload".encode())
                paths[key] = str(path.relative_to(root))
                hash_key = "mask_sha256" if key == "instance_mask" else f"{key}_sha256"
                hashes[hash_key] = sha256_file(path)
            record = {"sample_id": "000501", "paths": paths, "hashes": hashes}
            _verify_manifest([record], root, schedule_start=500)
            destination = root / "copied.png"
            source = root / paths["image"]
            _copy_exclusive_verified(source, destination, hashes["image_sha256"])
            _copy_exclusive_verified(source, destination, hashes["image_sha256"])
            self.assertEqual(destination.read_bytes(), source.read_bytes())

    def test_global_audit_catches_pose_and_pixel_duplicates(self) -> None:
        row = {
            "sample_id": "000001",
            "pixel_sha256": "a" * 64,
            "dhash64": "0" * 16,
            "signature": [],
            "body_pose": [0.0, 0.0, 1.0, 0.0],
            "target": None,
            "capture_room": "room_0",
            "pose_occupancy_key": ["room_0", 0, 0, 50, 0],
        }
        errors = _dedupe_errors([row, {**row, "sample_id": "000002"}])
        self.assertTrue(any("exact" in value for value in errors))
        self.assertTrue(any("viewpoint" in value for value in errors))

    def test_manifest_tail_recovery_is_narrow_and_audited(self) -> None:
        with tempfile.TemporaryDirectory(prefix="并行 测试 ") as temporary:
            root = Path(temporary)
            state = root / ".state"
            state.mkdir()
            manifest = root / "manifest.jsonl"
            first = json.dumps({"sample_id": "000001"}).encode() + b"\n"
            manifest.write_bytes(first + b'{"sample_id":"000002"')
            rows = _read_manifest_with_tail_recovery(manifest, state)
            self.assertEqual([row["sample_id"] for row in rows], ["000001"])
            self.assertEqual(manifest.read_bytes(), first)
            self.assertTrue(list(state.glob("manifest_torn_tail_*.bin")))
            manifest.write_bytes(first + json.dumps({"sample_id": "000002"}).encode())
            rows = _read_manifest_with_tail_recovery(manifest, state)
            self.assertEqual(len(rows), 2)
            self.assertTrue(manifest.read_bytes().endswith(b"\n"))

    def test_runtime_specific_derivation_hash_is_not_a_false_difference(self) -> None:
        left = {
            "source_world_sha256": "a" * 64,
            "human_label_count": 120,
            "camera_rig_added": "training_camera_rig",
            "derived_world": "/tmp/a/capture_world.sdf",
            "derived_world_sha256": "1" * 64,
            "created_utc": "one",
        }
        right = {
            **left,
            "derived_world": "/tmp/b/capture_world.sdf",
            "derived_world_sha256": "2" * 64,
            "created_utc": "two",
        }
        self.assertEqual(_stable_derivation_contract(left), _stable_derivation_contract(right))


if __name__ == "__main__":
    unittest.main(verbosity=2)
