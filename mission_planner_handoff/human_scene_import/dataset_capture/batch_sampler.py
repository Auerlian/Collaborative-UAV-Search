#!/usr/bin/env python3
"""Deterministic, on-demand geometry screening for the 2,500-frame batch.

This module deliberately does not build a 2,500-entry plan in memory.  A
caller asks for one candidate for a primary collection goal and attempt number;
the result is reproducible from the seed and request.  Every returned pose has
passed the same yaw-aware UAV collision-volume test and A* route validation as
the accepted Pilot poses.

The visibility tests in this module are planning hints.  Synchronized Gazebo
instance pixels and visible/full boxes remain authoritative at capture time.
"""

from __future__ import annotations

from collections import defaultdict
from pathlib import Path
from typing import Any, Iterator, Mapping, Sequence
import argparse
import hashlib
import json
import math
import random
import sys

try:  # Script execution from this directory.
    from camera_pose_sampler import (
        CameraPoseSampler,
        Human,
        Pose4,
        SamplingError,
        _box_corners,
        _normalise_angle,
    )
except ImportError:  # Package-style import.
    from .camera_pose_sampler import (
        CameraPoseSampler,
        Human,
        Pose4,
        SamplingError,
        _box_corners,
        _normalise_angle,
    )


POSE_TYPES = (
    "standing_raised",
    "seated",
    "squatting",
    "lying_back",
    "lying_side",
    "lying_diagonal",
)

ROOM_SPLITS: dict[str, tuple[str, ...]] = {
    "train": (
        "room_0",
        "room_1",
        "room_2",
        "room_5",
        "room_6",
        "room_9",
        "room_11",
        "room_15",
    ),
    "val": ("room_4", "room_12"),
    "test": ("room_7", "room_14"),
}

PRIMARY_ALIASES = {
    "single": "clear_single_person",
    "single_person": "clear_single_person",
    "clear_single": "clear_single_person",
    "clear_single_person": "clear_single_person",
    "multi": "multiple_people",
    "multiple": "multiple_people",
    "multiple_people": "multiple_people",
    "partial": "partially_occluded",
    "partial_occlusion": "partially_occluded",
    "partially_occluded": "partially_occluded",
    "small": "small_target",
    "small_target": "small_target",
    "empty": "negative",
    "negative": "negative",
    "fully_occluded": "fully_occluded",
    "fully_occluded_target": "fully_occluded",
}

_VIEW_SECTORS: tuple[tuple[str, float], ...] = (
    ("front", 0.0),
    ("front_left_oblique", math.pi / 4),
    ("left", math.pi / 2),
    ("rear_left_oblique", 3 * math.pi / 4),
    ("rear", math.pi),
    ("rear_right_oblique", -3 * math.pi / 4),
    ("right", -math.pi / 2),
    ("front_right_oblique", -math.pi / 4),
)


def _stable_seed(value: Any) -> int:
    encoded = json.dumps(value, ensure_ascii=False, sort_keys=True, separators=(",", ":")).encode(
        "utf-8"
    )
    return int.from_bytes(hashlib.sha256(encoded).digest()[:8], "big")


def _normalise_primary(value: str) -> str:
    key = value.strip().lower().replace("-", "_").replace(" ", "_")
    if key not in PRIMARY_ALIASES:
        raise ValueError(f"Unsupported batch primary goal: {value!r}")
    return PRIMARY_ALIASES[key]


def _intrinsics_from_camera(camera: Mapping[str, Any]) -> dict[str, float]:
    """Read measured intrinsics when configured, with legacy nominal fallback.

    Accepted measured keys intentionally cover the forms used by the batch
    orchestrator and saved camera contract: ``intrinsics``,
    ``measured_intrinsics``, ``runtime_intrinsics`` or ``camera_info``.  Each
    may contain fx/fy/cx/cy or a flat/nested K matrix.
    """

    for key in ("intrinsics", "measured_intrinsics", "runtime_intrinsics", "camera_info"):
        candidate = camera.get(key)
        if not isinstance(candidate, Mapping):
            continue
        if all(name in candidate for name in ("fx", "fy", "cx", "cy")):
            return {name: float(candidate[name]) for name in ("fx", "fy", "cx", "cy")}
        matrix = candidate.get("K", candidate.get("k"))
        if isinstance(matrix, Sequence) and not isinstance(matrix, (str, bytes)):
            flat: list[float]
            if len(matrix) == 3 and all(
                isinstance(row, Sequence) and not isinstance(row, (str, bytes)) for row in matrix
            ):
                flat = [float(item) for row in matrix for item in row]  # type: ignore[arg-type]
            else:
                flat = [float(item) for item in matrix]
            if len(flat) == 9:
                return {"fx": flat[0], "fy": flat[4], "cx": flat[2], "cy": flat[5]}
    nominal = camera.get("nominal_intrinsics")
    if not isinstance(nominal, Mapping):
        raise SamplingError("camera intrinsics are absent")
    return {name: float(nominal[name]) for name in ("fx", "fy", "cx", "cy")}


class _BatchGeometrySampler(CameraPoseSampler):
    """CameraPoseSampler extensions for batch-only goal predicates."""

    def _project_aabb(self, sensor_pose: Pose4, human: Human) -> dict[str, Any] | None:
        intrinsics = _intrinsics_from_camera(self.camera)
        fx, fy = intrinsics["fx"], intrinsics["fy"]
        cx, cy = intrinsics["cx"], intrinsics["cy"]
        pixels: list[tuple[float, float]] = []
        for point in _box_corners(human.bounds.lower, human.bounds.upper):
            forward, left, up = self._camera_coordinates(sensor_pose, point)
            if forward <= 1e-6:
                continue
            pixels.append((cx - fx * left / forward, cy - fy * up / forward))
        if not pixels:
            return None
        raw = [
            min(pixel[0] for pixel in pixels),
            min(pixel[1] for pixel in pixels),
            max(pixel[0] for pixel in pixels),
            max(pixel[1] for pixel in pixels),
        ]
        width, height = int(self.camera["width"]), int(self.camera["height"])
        clipped = [
            max(0.0, min(width - 1.0, raw[0])),
            max(0.0, min(height - 1.0, raw[1])),
            max(0.0, min(width - 1.0, raw[2])),
            max(0.0, min(height - 1.0, raw[3])),
        ]
        intersects = raw[2] >= 0 and raw[0] < width and raw[3] >= 0 and raw[1] < height
        return {
            "raw_full_aabb_box_px": raw,
            "clipped_full_aabb_box_px": clipped if intersects else None,
            "intersects_image": intersects,
            "truncated_hint": intersects and any(abs(a - b) > 1e-9 for a, b in zip(raw, clipped)),
            "planning_intrinsics": intrinsics,
        }

    @staticmethod
    def _visible_like(visibility: list[dict[str, Any]]) -> list[dict[str, Any]]:
        return [
            row
            for row in visibility
            if row["status"] in {"visible", "partially_occluded", "truncated"}
            and int(row.get("clear_sample_rays", 0)) > 0
        ]

    def _goal_accepts(
        self,
        goal: dict[str, Any],
        target: Human | None,
        visibility: list[dict[str, Any]],
    ) -> tuple[bool, str]:
        kind = str(goal["kind"])
        by_id = {row["human_id"]: row for row in visibility}
        visible_like = self._visible_like(visibility)

        if kind == "clear_single_person":
            hint = by_id.get(target.human_id) if target else None
            projection = hint.get("projection") if hint else None
            clear = int(hint.get("clear_sample_rays", 0)) if hint else 0
            accepted = bool(
                target
                and hint
                and len(visible_like) == 1
                and visible_like[0]["human_id"] == target.human_id
                and hint.get("occlusion_status_before_truncation") == "visible"
                and hint.get("status") == "visible"
                and clear >= 5
                and projection
                and projection.get("intersects_image")
                and not projection.get("truncated_hint")
            )
            return (
                accepted,
                f"clear target rays={clear}; geometry-visible humans={len(visible_like)}; "
                f"untruncated={bool(projection and not projection.get('truncated_hint'))}",
            )

        if kind == "small_target":
            hint = by_id.get(target.human_id) if target else None
            projection = hint.get("projection") if hint else None
            clipped = projection.get("clipped_full_aabb_box_px") if projection else None
            box_height = (float(clipped[3]) - float(clipped[1])) if clipped else math.inf
            minimum = float(goal.get("minimum_planning_height_px", 8.0))
            maximum = float(goal.get("maximum_planning_height_px", 48.0))
            accepted = bool(
                target
                and hint
                and hint.get("status") in {"visible", "partially_occluded", "truncated"}
                and int(hint.get("clear_sample_rays", 0)) > 0
                and minimum <= box_height <= maximum
            )
            return (
                accepted,
                f"projected target height={box_height:.3f}px; planning range=[{minimum},{maximum}]px",
            )

        accepted, reason = super()._goal_accepts(goal, target, visibility)
        if kind == "fully_occluded" and accepted and visible_like:
            return False, (
                "fully occluded negative requires no other geometry-visible people; "
                f"found {len(visible_like)}"
            )
        return accepted, reason


class BatchCandidateGenerator:
    """Generate one deterministic, fully geometry-screened batch candidate.

    ``requirement`` is an optional mapping.  Supported selectors are ``room``
    or ``capture_room``, ``pose_type``, ``target_id``, ``sample_index`` (or
    ``ordinal``), ``trajectory_id``, ``view_sector`` and ``trajectory_span``.
    Unknown keys are retained in the returned audit metadata.
    """

    split_rooms = ROOM_SPLITS

    def __init__(
        self,
        config_path: Path | str | None = None,
        seed: int = 20261114,
        world_path: Path | str | None = None,
    ) -> None:
        self.seed = int(seed)
        self.sampler = _BatchGeometrySampler(config_path=config_path, world_path=world_path)
        self.config_path = self.sampler.config_path
        self.camera_intrinsics = _intrinsics_from_camera(self.sampler.camera)
        self._layout_rows = {
            str(row["human_id"]): row
            for row in json.loads(self.sampler.layout_path.read_text(encoding="utf-8"))["people"]
        }
        self._human_yaw = {
            human_id: float(row.get("yaw_rad", row.get("rpy_rad", [0.0, 0.0, 0.0])[2]))
            for human_id, row in self._layout_rows.items()
        }
        self._by_room: dict[str, list[Human]] = defaultdict(list)
        for human in self.sampler.humans:
            self._by_room[human.room].append(human)
        for people in self._by_room.values():
            people.sort(key=lambda human: human.human_id)
        actual_rooms = set(self._by_room)
        configured_rooms = {room for rooms in ROOM_SPLITS.values() for room in rooms}
        if actual_rooms != configured_rooms:
            raise SamplingError(
                f"fixed batch room split differs from layout: missing={sorted(actual_rooms-configured_rooms)}, "
                f"extra={sorted(configured_rooms-actual_rooms)}"
            )
        self._room_centres = {
            room: (
                sum(human.centre[0] for human in people) / len(people),
                sum(human.centre[1] for human in people) / len(people),
                sum(human.centre[2] for human in people) / len(people),
            )
            for room, people in self._by_room.items()
        }
        self._structural_walls = sorted(
            (
                obstacle
                for obstacle in self.sampler.obstacles
                if obstacle.kind == "structure"
                and (obstacle.name.startswith("wall_") or obstacle.name.endswith("_wall"))
            ),
            key=lambda obstacle: obstacle.name,
        )
        if not self._structural_walls:
            raise SamplingError("batch fully-occluded sampling found no structural walls")

        offset_z = float(self.sampler.camera["body_to_sensor_xyz_m"][2])
        self._min_sensor_z = max(
            self.sampler.min_body_z + offset_z,
            float(self.sampler.sampling["target_sensor_height_min_m"]),
        )
        self._max_sensor_z = min(
            self.sampler.max_body_z + offset_z,
            float(self.sampler.sampling["target_sensor_height_max_m"]),
        )
        if self._min_sensor_z > self._max_sensor_z:
            raise SamplingError("batch sensor-height interval is empty")

    @staticmethod
    def _as_requirement(requirement: Mapping[str, Any] | None) -> dict[str, Any]:
        return dict(requirement or {})

    @staticmethod
    def _ordinal(requirement: Mapping[str, Any], attempt_index: int) -> int:
        for key in ("sample_index", "ordinal", "quota_index", "index"):
            if key in requirement:
                return int(requirement[key])
        return int(attempt_index)

    def _request_rng(
        self,
        primary: str,
        split: str,
        requirement: Mapping[str, Any],
        attempt_index: int,
    ) -> random.Random:
        return random.Random(
            _stable_seed(
                {
                    "seed": self.seed,
                    "primary_goal": primary,
                    "split": split,
                    "requirement": dict(requirement),
                    "attempt_index": int(attempt_index),
                }
            )
        )

    def _requested_room(
        self,
        split: str,
        requirement: Mapping[str, Any],
        ordinal: int,
    ) -> str | None:
        explicit = requirement.get("capture_room", requirement.get("room", requirement.get("room_id")))
        if explicit is not None:
            room = str(explicit)
            return room if room in ROOM_SPLITS[split] else None
        rooms = ROOM_SPLITS[split]
        return rooms[(_stable_seed((self.seed, split, ordinal, "room")) + ordinal) % len(rooms)]

    def _target_for_request(
        self,
        split: str,
        room: str,
        requirement: Mapping[str, Any],
        ordinal: int,
        retry_index: int = 0,
    ) -> Human | None:
        explicit = requirement.get("target_id", requirement.get("human_id"))
        if explicit is not None:
            target = self.sampler.human_by_id.get(str(explicit))
            return target if target and target.room == room and target.room in ROOM_SPLITS[split] else None
        requested_pose = requirement.get("pose_type")
        if requested_pose is not None and str(requested_pose) not in POSE_TYPES:
            return None
        if requested_pose is None:
            pose_type = POSE_TYPES[(ordinal // max(1, len(ROOM_SPLITS[split]))) % len(POSE_TYPES)]
        else:
            pose_type = str(requested_pose)
        pool = [human for human in self._by_room[room] if human.pose_type == pose_type]
        if not pool:
            # Every room contains all six poses, but retaining this fallback
            # makes a future layout failure explicit at render validation.
            pool = list(self._by_room[room])
        # A retry may advance to another person of the same requested pose.
        # The pose and room stay fixed, preserving quota accounting while an
        # occlusion/collision dead end can recover without caller-side target
        # catalog knowledge.  Explicit target_id requests never move.
        index = (
            _stable_seed((self.seed, split, room, pose_type)) + ordinal + int(retry_index)
        ) % len(pool)
        return pool[index]

    def _sensor_z(self, desired: float) -> float:
        return min(self._max_sensor_z, max(self._min_sensor_z, desired))

    def _sector(
        self,
        requirement: Mapping[str, Any],
        ordinal: int,
        rng: random.Random,
    ) -> tuple[str, float]:
        requested = requirement.get("view_sector")
        if requested is not None:
            matches = [entry for entry in _VIEW_SECTORS if entry[0] == str(requested)]
            if not matches:
                raise ValueError(f"unsupported view_sector {requested!r}")
            return matches[0]
        base = (_stable_seed((self.seed, ordinal, "sector")) + ordinal) % len(_VIEW_SECTORS)
        # Rotate the start by a request-specific amount while keeping even
        # eight-sector cycling over successive ordinals.
        return _VIEW_SECTORS[(base + rng.randrange(len(_VIEW_SECTORS))) % len(_VIEW_SECTORS)]

    def _target_ring_proposals(
        self,
        target: Human,
        primary: str,
        requirement: Mapping[str, Any],
        ordinal: int,
        rng: random.Random,
    ) -> Iterator[tuple[Pose4, dict[str, Any]]]:
        target_yaw = self._human_yaw[target.human_id]
        requested_sector = requirement.get("view_sector")
        sector_entries = list(_VIEW_SECTORS)
        if requested_sector is not None:
            sector_entries = [entry for entry in sector_entries if entry[0] == str(requested_sector)]
            if not sector_entries:
                raise ValueError(f"unsupported view_sector {requested_sector!r}")
        else:
            rotation = (_stable_seed((self.seed, ordinal, target.human_id)) + ordinal) % len(sector_entries)
            sector_entries = sector_entries[rotation:] + sector_entries[:rotation]

        if primary == "clear_single_person":
            distances = [0.62, 0.76, 0.92, 1.10, 1.30, 1.55, 1.85]
            yaw_offsets = [-0.25, -0.14, 0.0, 0.14, 0.25]
            z_offsets = [-0.22, -0.10, 0.0, 0.10, 0.22]
        elif primary == "partially_occluded":
            distances = [1.0, 1.25, 1.55, 1.90, 2.30, 2.80, 3.30]
            yaw_offsets = [-0.12, -0.06, 0.0, 0.06, 0.12]
            z_offsets = [-0.18, -0.08, 0.0, 0.08, 0.18]
        else:  # small_target
            distances = [2.8, 3.3, 3.8, 4.4, 5.0, 5.8, 6.6]
            yaw_offsets = [-0.18, -0.10, 0.0, 0.10, 0.18]
            z_offsets = [-0.18, -0.08, 0.0, 0.08, 0.18]
        rng.shuffle(distances)
        rng.shuffle(yaw_offsets)
        rng.shuffle(z_offsets)

        # Bounded cross product: up to 56 target rings per request.  Small
        # continuous jitter prevents a discrete pose lattice while retaining
        # deterministic replay.
        emitted = 0
        # Distance-first ordering puts all eight view sectors inside even a
        # small attempt budget.  This matters for people next to the exterior
        # walls, where only one or two sides can contain a UAV body.
        for distance_index, distance in enumerate(distances):
            for sector_name, sector_offset in sector_entries:
                viewpoint_angle = target_yaw + sector_offset
                look_yaw = _normalise_angle(viewpoint_angle + math.pi)
                yaw_offset = yaw_offsets[(distance_index + emitted + ordinal) % len(yaw_offsets)]
                z_offset = z_offsets[(emitted + ordinal) % len(z_offsets)]
                jitter_angle = math.radians(rng.uniform(-2.0, 2.0))
                jitter_distance = rng.uniform(-0.045, 0.045)
                actual_view = viewpoint_angle + jitter_angle
                actual_distance = max(0.58, distance + jitter_distance)
                x = target.centre[0] + actual_distance * math.cos(actual_view)
                y = target.centre[1] + actual_distance * math.sin(actual_view)
                z = self._sensor_z(target.centre[2] + z_offset + rng.uniform(-0.02, 0.02))
                yaw = _normalise_angle(look_yaw + jitter_angle + yaw_offset)
                yield (x, y, z, yaw), {
                        "view_sector": sector_name,
                        "viewpoint_world_azimuth_rad": _normalise_angle(actual_view),
                        "viewpoint_world_azimuth_deg": math.degrees(_normalise_angle(actual_view)),
                        "target_model_yaw_rad": target_yaw,
                        "nominal_distance_m": distance,
                        "actual_target_centre_distance_m": math.dist((x, y, z), target.centre),
                        "horizontal_image_offset_yaw_rad": yaw_offset,
                        "sensor_target_height_offset_m": z - target.centre[2],
                }
                emitted += 1
                if emitted >= 56:
                    return

    def _multi_proposals(
        self,
        target: Human,
        ordinal: int,
        rng: random.Random,
    ) -> Iterator[tuple[Pose4, dict[str, Any]]]:
        neighbours = sorted(
            (human for human in self._by_room[target.room] if human.human_id != target.human_id),
            key=lambda human: (math.dist(human.centre, target.centre), human.human_id),
        )
        pair_sizes = (2, 3, 4)
        emitted = 0
        for group_size in pair_sizes:
            group = [target, *neighbours[: group_size - 1]]
            centre = tuple(sum(human.centre[axis] for human in group) / len(group) for axis in range(3))
            angles = [2 * math.pi * index / 12 for index in range(12)]
            rotation = rng.randrange(len(angles))
            angles = angles[rotation:] + angles[:rotation]
            distances = [1.8, 2.2, 2.7, 3.2, 3.8, 4.5]
            rng.shuffle(distances)
            for viewpoint_angle in angles:
                for distance in distances[:2]:
                    actual_angle = viewpoint_angle + math.radians(rng.uniform(-2.0, 2.0))
                    x = centre[0] + distance * math.cos(actual_angle)
                    y = centre[1] + distance * math.sin(actual_angle)
                    z = self._sensor_z(centre[2] + rng.uniform(-0.18, 0.18))
                    look = math.atan2(centre[1] - y, centre[0] - x)
                    yaw_offset = rng.uniform(-0.10, 0.10)
                    yield (x, y, z, _normalise_angle(look + yaw_offset)), {
                        "view_sector": "group_orbit",
                        "viewpoint_world_azimuth_rad": _normalise_angle(actual_angle),
                        "viewpoint_world_azimuth_deg": math.degrees(_normalise_angle(actual_angle)),
                        "nominal_distance_m": distance,
                        "actual_target_centre_distance_m": math.dist((x, y, z), target.centre),
                        "planned_group_human_ids": [human.human_id for human in group],
                        "planned_group_size": group_size,
                        "horizontal_image_offset_yaw_rad": yaw_offset,
                    }
                    emitted += 1
                    if emitted >= 48:
                        return

    def _negative_proposals(
        self,
        room: str,
        ordinal: int,
        rng: random.Random,
    ) -> Iterator[tuple[Pose4, dict[str, Any]]]:
        centre = self._room_centres[room]
        emitted = 0
        radii = [0.0, 0.45, 0.85, 1.25, 1.75, 2.25]
        rng.shuffle(radii)
        angles = [2 * math.pi * index / 16 for index in range(16)]
        rotation = (_stable_seed((self.seed, room, ordinal, "negative")) + ordinal) % len(angles)
        angles = angles[rotation:] + angles[:rotation]
        for angle in angles:
            for radius in radii[:3]:
                x = centre[0] + radius * math.cos(angle) + rng.uniform(-0.05, 0.05)
                y = centre[1] + radius * math.sin(angle) + rng.uniform(-0.05, 0.05)
                z = self._sensor_z(rng.uniform(self._min_sensor_z, self._max_sensor_z))
                # Face away from the room population; additional quarter-turn
                # variants cover blank walls and furniture close-ups.
                facing_variant = (emitted + ordinal) % 3
                yaw = angle + (0.0, math.pi / 2, -math.pi / 2)[facing_variant]
                yaw = _normalise_angle(yaw + math.radians(rng.uniform(-3.0, 3.0)))
                yield (x, y, z, yaw), {
                    "view_sector": "empty_room_away_view",
                    "viewpoint_world_azimuth_rad": _normalise_angle(angle),
                    "viewpoint_world_azimuth_deg": math.degrees(_normalise_angle(angle)),
                    "room_centroid_world_xyz": list(centre),
                    "nominal_distance_m": radius,
                    "negative_search_policy": "camera around room centroid facing away/sideways",
                }
                emitted += 1
                if emitted >= 48:
                    return

    def _wall_occlusion_proposals(
        self,
        target: Human,
        ordinal: int,
        rng: random.Random,
    ) -> Iterator[tuple[Pose4, dict[str, Any]]]:
        def wall_distance(wall: Any) -> float:
            cx = (wall.lower[0] + wall.upper[0]) / 2
            cy = (wall.lower[1] + wall.upper[1]) / 2
            return math.hypot(cx - target.centre[0], cy - target.centre[1])

        walls = sorted(self._structural_walls, key=lambda wall: (wall_distance(wall), wall.name))[:16]
        # Rotate equally plausible walls by request so repeated target views do
        # not converge on one wall segment.
        if walls:
            rotation = (_stable_seed((self.seed, target.human_id, ordinal, "wall")) + ordinal) % len(walls)
            walls = walls[rotation:] + walls[:rotation]
        emitted = 0
        for wall in walls:
            wall_centre = (
                (wall.lower[0] + wall.upper[0]) / 2,
                (wall.lower[1] + wall.upper[1]) / 2,
            )
            width_x = wall.upper[0] - wall.lower[0]
            width_y = wall.upper[1] - wall.lower[1]
            if width_x <= width_y:  # wall plane runs along y; normal is x
                normal = (1.0, 0.0)
                half_thickness = width_x / 2
                along_axis = 1
            else:  # wall plane runs along x; normal is y
                normal = (0.0, 1.0)
                half_thickness = width_y / 2
                along_axis = 0
            signed_target = (
                (target.centre[0] - wall_centre[0]) * normal[0]
                + (target.centre[1] - wall_centre[1]) * normal[1]
            )
            if abs(signed_target) < half_thickness + 0.02:
                continue
            camera_side = -1.0 if signed_target >= 0 else 1.0
            clearances = [0.55, 0.75, 1.0, 1.30, 1.65]
            rng.shuffle(clearances)
            for clearance in clearances[:3]:
                # Align along the target-wall intersection, then perturb along
                # the wall while keeping all target rays likely to cross it.
                if along_axis == 1:
                    along = min(wall.upper[1] - 0.10, max(wall.lower[1] + 0.10, target.centre[1]))
                    x = wall_centre[0] + camera_side * (half_thickness + clearance)
                    y = along + rng.uniform(-0.10, 0.10)
                else:
                    along = min(wall.upper[0] - 0.10, max(wall.lower[0] + 0.10, target.centre[0]))
                    x = along + rng.uniform(-0.10, 0.10)
                    y = wall_centre[1] + camera_side * (half_thickness + clearance)
                z = self._sensor_z(target.centre[2] + rng.uniform(-0.04, 0.04))
                yaw = math.atan2(target.centre[1] - y, target.centre[0] - x)
                yield (x, y, z, _normalise_angle(yaw)), {
                    "view_sector": "across_structural_wall",
                    "viewpoint_world_azimuth_rad": math.atan2(y - target.centre[1], x - target.centre[0]),
                    "viewpoint_world_azimuth_deg": math.degrees(
                        math.atan2(y - target.centre[1], x - target.centre[0])
                    ),
                    "nominal_distance_m": math.dist((x, y, z), target.centre),
                    "actual_target_centre_distance_m": math.dist((x, y, z), target.centre),
                    "planned_blocking_wall": wall.name,
                    "planned_wall_source": wall.source,
                    "wall_clearance_m": clearance,
                }
                emitted += 1
                if emitted >= 48:
                    return

    @staticmethod
    def _goal(primary: str) -> dict[str, Any]:
        if primary == "clear_single_person":
            return {"name": primary, "kind": "clear_single_person"}
        if primary == "multiple_people":
            return {"name": primary, "kind": "multi", "minimum_visible_humans": 2}
        if primary == "partially_occluded":
            return {"name": primary, "kind": "partial_occlusion"}
        if primary == "small_target":
            return {
                "name": primary,
                "kind": "small_target",
                # Geometry AABBs are deliberately a loose pre-screen.  The
                # rendered visible-mask box enforces the final >=10 px policy.
                "minimum_planning_height_px": 8.0,
                "maximum_planning_height_px": 48.0,
            }
        if primary == "negative":
            return {"name": primary, "kind": "negative"}
        if primary == "fully_occluded":
            return {"name": primary, "kind": "fully_occluded"}
        raise ValueError(primary)

    def candidate(
        self,
        primary_goal: str,
        split: str,
        requirement: Mapping[str, Any] | None = None,
        attempt_index: int = 0,
    ) -> dict[str, Any] | None:
        """Return one screened candidate or ``None`` after a bounded search."""

        primary = _normalise_primary(primary_goal)
        split_name = split.strip().lower()
        if split_name not in ROOM_SPLITS:
            raise ValueError(f"Unsupported split {split!r}; expected train, val or test")
        if int(attempt_index) < 0:
            raise ValueError("attempt_index must be non-negative")
        request = self._as_requirement(requirement)
        generation_request = dict(request)
        # First try the requested view family.  Some furniture-supported
        # figures have a wall immediately behind one side, so after eight
        # audited failures rotate through the other horizontal sectors while
        # keeping the same pose and split.  The requested and actual sectors
        # are both retained for the final coverage report.
        if int(attempt_index) >= 8 and not bool(request.get("strict_view_sector", False)):
            generation_request.pop("view_sector", None)
        if int(attempt_index) >= 16 and not bool(request.get("strict_pose_type", False)):
            generation_request.pop("pose_type", None)
        ordinal = self._ordinal(request, int(attempt_index))
        # A requirement fixes the split, pose and trajectory family.  Retries
        # may move to another room inside that same split when one target is
        # boxed in by walls or furniture; this prevents a single unlucky room
        # choice from exhausting the formal quota.
        room = self._requested_room(split_name, request, ordinal + int(attempt_index))
        if room is None:
            return None
        rng = self._request_rng(primary, split_name, request, int(attempt_index))
        target = None if primary == "negative" else self._target_for_request(
            split_name, room, generation_request, ordinal, int(attempt_index)
        )
        if primary != "negative" and target is None:
            return None
        goal = self._goal(primary)

        proposals: Iterator[tuple[Pose4, dict[str, Any]]]
        if primary in {"clear_single_person", "partially_occluded", "small_target"}:
            assert target is not None
            proposals = self._target_ring_proposals(target, primary, generation_request, ordinal, rng)
        elif primary == "multiple_people":
            assert target is not None
            proposals = self._multi_proposals(target, ordinal, rng)
        elif primary == "negative":
            proposals = self._negative_proposals(room, ordinal, rng)
        else:
            assert target is not None
            proposals = self._wall_occlusion_proposals(target, ordinal, rng)

        # Failed proposals stop before A* in CameraPoseSampler._evaluate.
        # Returned candidates always include a fresh full A* proof.
        maximum = min(64, max(1, int(request.get("geometry_attempt_budget", 48))))
        failure_reasons: list[str] = []
        for proposal_number, (sensor_pose, view) in enumerate(proposals, start=1):
            if proposal_number > maximum:
                break
            if primary == "negative":
                nearest_room = min(
                    self._room_centres,
                    key=lambda candidate_room: math.hypot(
                        sensor_pose[0] - self._room_centres[candidate_room][0],
                        sensor_pose[1] - self._room_centres[candidate_room][1],
                    ),
                )
                if nearest_room != room:
                    if len(failure_reasons) < 12:
                        failure_reasons.append(
                            f"proposal {proposal_number}: nearest room centroid is {nearest_room}, expected {room}"
                        )
                    continue
                view["capture_room_assignment"] = {
                    "room": room,
                    "method": "nearest fixed-layout human-population centroid",
                }
            try:
                candidate, reason = self.sampler._evaluate(
                    goal,
                    sensor_pose,
                    target.human_id if target is not None else None,
                    "deterministic continuous batch geometry search",
                )
            except SamplingError as error:
                # A continuous segment can invalidate a coarse A* endpoint
                # even after its grid nodes were free.  That proposal is not a
                # valid candidate; continue the bounded search and preserve a
                # short diagnostic in memory instead of aborting the batch.
                candidate, reason = None, f"geometry/path validator rejected proposal: {error}"
            if candidate is None:
                if len(failure_reasons) < 12:
                    failure_reasons.append(f"proposal {proposal_number}: {reason}")
                continue
            digest_payload = {
                "seed": self.seed,
                "primary_goal": primary,
                "split": split_name,
                "requirement": request,
                "attempt_index": int(attempt_index),
                "proposal_number": proposal_number,
                "sensor_pose": [round(value, 12) for value in sensor_pose],
            }
            digest = hashlib.sha256(
                json.dumps(digest_payload, sort_keys=True, separators=(",", ":")).encode("utf-8")
            ).hexdigest()
            trajectory_span = max(1, int(request.get("trajectory_span", 8)))
            trajectory_id = str(
                request.get(
                    "trajectory_id",
                    f"{split_name}_{room}_{primary}_{ordinal // trajectory_span:05d}",
                )
            )
            candidate.update(
                {
                    "candidate_id": f"batch_{digest[:20]}",
                    "candidate_sha256": digest,
                    "primary_goal": primary,
                    "split": split_name,
                    "capture_room": room,
                    "layout_id": str(self.sampler.config["world"]["source_version"]),
                    "capture_group": f"{split_name}:{room}:{trajectory_id}",
                    "trajectory_id": trajectory_id,
                    "batch_seed": self.seed,
                    "batch_ordinal": ordinal,
                    "batch_attempt_index": int(attempt_index),
                    "geometry_proposal_number": proposal_number,
                    "geometry_attempt_budget": maximum,
                    "geometry_failure_reasons_before_acceptance": failure_reasons,
                    "target_id": target.human_id if target else None,
                    "target_pose_type": target.pose_type if target else None,
                    "target_room": target.room if target else None,
                    "view": view,
                    "request": request,
                    "effective_generation_request": generation_request,
                    "planning_intrinsics": dict(self.camera_intrinsics),
                    "planning_visibility_is_authoritative": False,
                    "authoritative_render_validation_required": True,
                    "room_split_contract": {key: list(value) for key, value in ROOM_SPLITS.items()},
                }
            )
            return candidate
        return None

    def candidate_from_template(
        self,
        primary_goal: str,
        split: str,
        requirement: Mapping[str, Any],
        attempt_index: int,
        template: Mapping[str, Any],
    ) -> dict[str, Any] | None:
        """Perturb a previously rendered safe view and revalidate it fully.

        This is primarily useful for sparse exact-single regions.  The prior
        pose is only a proposal seed: the new pose still passes the current
        collision test, complete scene-visibility test and a fresh A* route.
        """

        primary = _normalise_primary(primary_goal)
        split_name = str(split).lower()
        if primary not in {
            "clear_single_person", "small_target", "partially_occluded", "multiple_people"
        }:
            return None
        target_id = str(template.get("target_id", ""))
        target = self.sampler.human_by_id.get(target_id)
        if target is None or target.room not in ROOM_SPLITS.get(split_name, ()):
            return None
        raw_pose = template.get("sensor_pose")
        if not isinstance(raw_pose, Sequence) or isinstance(raw_pose, (str, bytes)) or len(raw_pose) != 4:
            return None
        base = tuple(float(value) for value in raw_pose)
        dx, dy = base[0] - target.centre[0], base[1] - target.centre[1]
        base_distance = math.hypot(dx, dy)
        if base_distance < 0.2:
            return None
        base_angle = math.atan2(dy, dx)
        request = dict(requirement)
        variant = int(request.get("sample_index", 0)) * 257 + int(attempt_index)
        rng = random.Random(_stable_seed((self.seed, "template", template.get("sample_id"), variant)))
        # First vary framing yaw at the already proven position.  A change of
        # more than three degrees is outside the near-duplicate pose gate and
        # is far less likely to cross a nearby wall than translating the UAV.
        # Later modes add a controlled local orbit for distance/height cover.
        local_mode = int(attempt_index) % 16
        framing_degrees = (-4.0, 4.0, -7.0, 7.0, -10.0, 10.0, -13.0, 13.0)
        if local_mode < 8:
            angle_step = 0.0
            distance_step = (
                (0.28, 0.36, 0.45, 0.55, 0.66, 0.78, 0.90, 1.02)[local_mode]
                if primary == "small_target" else 0.0
            )
            z_step = 0.0
            framing = math.radians(
                (-2.0, 2.0, -3.5, 3.5, -5.0, 5.0, -6.5, 6.5)[local_mode]
                if primary == "small_target" else framing_degrees[local_mode]
            )
        else:
            orbit_mode = local_mode - 8
            angle_step = math.radians((-8, 8, -14, 14, -20, 20, -26, 26)[orbit_mode])
            distance_step = (-0.28, -0.28, 0.28, 0.28, -0.16, -0.16, 0.16, 0.16)[orbit_mode]
            z_step = (-0.08, 0.08, -0.08, 0.08, -0.14, 0.14, -0.14, 0.14)[orbit_mode]
            framing = math.radians((-3, 3, -5, 5, -7, 7, -9, 9)[orbit_mode])
        angle = base_angle + angle_step
        distance = max(0.78, base_distance + distance_step)
        x = target.centre[0] + distance * math.cos(angle)
        y = target.centre[1] + distance * math.sin(angle)
        z = self._sensor_z(base[2] + z_step)
        look = math.atan2(target.centre[1] - y, target.centre[0] - x)
        sensor_pose: Pose4 = (x, y, z, _normalise_angle(look + framing))
        goal = self._goal(primary)
        try:
            candidate, _ = self.sampler._evaluate(
                goal, sensor_pose, target_id,
                f"fresh geometry validation of local variant from accepted template {template.get('sample_id')}",
            )
        except SamplingError:
            return None
        if candidate is None:
            return None
        digest = hashlib.sha256(
            json.dumps(
                {
                    "seed": self.seed,
                    "template": template.get("sample_id"),
                    "requirement": request,
                    "attempt": int(attempt_index),
                    "sensor_pose": [round(value, 12) for value in sensor_pose],
                },
                sort_keys=True,
                separators=(",", ":"),
            ).encode("utf-8")
        ).hexdigest()
        target_yaw = self._human_yaw[target_id]
        relative = _normalise_angle(angle - target_yaw)
        trajectory_id = str(request.get("trajectory_id", f"{split_name}_{target.room}_{primary}_template"))
        candidate.update(
            {
                "candidate_id": f"batch_template_{digest[:20]}",
                "candidate_sha256": digest,
                "primary_goal": primary,
                "split": split_name,
                "capture_room": target.room,
                "layout_id": str(self.sampler.config["world"]["source_version"]),
                "capture_group": f"{split_name}:{target.room}:{trajectory_id}",
                "trajectory_id": trajectory_id,
                "batch_seed": self.seed,
                "batch_attempt_index": int(attempt_index),
                "target_id": target_id,
                "target_pose_type": target.pose_type,
                "target_room": target.room,
                "view": {
                    "view_sector": "template_local_orbit",
                    "viewpoint_world_azimuth_rad": _normalise_angle(angle),
                    "viewpoint_world_azimuth_deg": math.degrees(_normalise_angle(angle)),
                    "relative_to_human_yaw_rad": relative,
                    "actual_target_centre_distance_m": math.dist((x, y, z), target.centre),
                    "template_sample_id": template.get("sample_id"),
                    "horizontal_image_offset_yaw_rad": framing,
                },
                "request": request,
                "effective_generation_request": {**request, "template_sample_id": template.get("sample_id")},
                "planning_intrinsics": dict(self.camera_intrinsics),
                "planning_visibility_is_authoritative": False,
                "authoritative_render_validation_required": True,
                "room_split_contract": {key: list(value) for key, value in ROOM_SPLITS.items()},
            }
        )
        return candidate

    def smoke(
        self,
        count: int = 3,
        goals: Sequence[str] = ("clear_single_person",),
        split: str = "train",
        requirement: Mapping[str, Any] | None = None,
    ) -> list[dict[str, Any]]:
        """Small no-Gazebo CLI/API probe; unsuccessful requests are explicit."""

        results: list[dict[str, Any]] = []
        for index in range(int(count)):
            primary = goals[index % len(goals)]
            request = {**dict(requirement or {}), "sample_index": index}
            candidate = None
            used_attempt = None
            for retry in range(8):
                used_attempt = index * 8 + retry
                candidate = self.candidate(primary, split, request, attempt_index=used_attempt)
                if candidate is not None:
                    break
            results.append(
                candidate
                if candidate is not None
                else {
                    "status": "NO_GEOMETRY_CANDIDATE_WITHIN_BUDGET",
                    "primary_goal": _normalise_primary(primary),
                    "split": split,
                    "request": request,
                    "attempt_index": used_attempt,
                    "retry_budget": 8,
                }
            )
        return results


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=Path(__file__).with_name("config.yaml"))
    parser.add_argument("--world", type=Path, default=None)
    parser.add_argument("--seed", type=int, default=20261114)
    parser.add_argument("--count", type=int, default=3)
    parser.add_argument(
        "--goal",
        action="append",
        default=None,
        help="Primary goal; repeat to cycle goals (default: clear_single_person)",
    )
    parser.add_argument("--split", choices=tuple(ROOM_SPLITS), default="train")
    parser.add_argument("--room", default=None)
    parser.add_argument("--pose-type", choices=POSE_TYPES, default=None)
    parser.add_argument("--output", type=Path, default=None)
    parser.add_argument("--compact", action="store_true")
    args = parser.parse_args(argv)
    if args.count < 1:
        parser.error("--count must be positive")
    requirement = {
        **({"room": args.room} if args.room else {}),
        **({"pose_type": args.pose_type} if args.pose_type else {}),
    }
    try:
        generator = BatchCandidateGenerator(
            config_path=args.config.resolve(),
            seed=args.seed,
            world_path=args.world.resolve() if args.world else None,
        )
        results = generator.smoke(
            count=args.count,
            goals=args.goal or ["clear_single_person"],
            split=args.split,
            requirement=requirement,
        )
    except (OSError, ValueError, SamplingError) as error:
        print(f"BATCH SAMPLER FAIL: {error}", file=sys.stderr)
        return 2
    payload = {
        "status": (
            "PASS"
            if all(row.get("candidate_id") for row in results)
            else "PARTIAL_NO_RENDER_VALIDATION"
        ),
        "seed": args.seed,
        "split": args.split,
        "room_split_contract": {key: list(value) for key, value in ROOM_SPLITS.items()},
        "results": results,
    }
    encoded = json.dumps(payload, ensure_ascii=False, indent=None if args.compact else 2)
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(encoded + "\n", encoding="utf-8")
    print(encoded)
    return 0 if payload["status"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())
