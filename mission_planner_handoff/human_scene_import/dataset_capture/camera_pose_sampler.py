#!/usr/bin/env python3
"""Deterministic, geometry-screened camera poses for the ten-frame pilot.

The sampler treats each configured pose as the world pose of the *sensor*.
It converts that pose to the derived rig's body pose using the configured
body-to-sensor offset, tests the real UAV collision-box dimensions, and finds
an A* route from one of the audited ``drone_spawn_*`` frames.

Visibility computed here is deliberately a geometry hint.  Instance pixels
and the visible/full bounding-box sensors remain authoritative during capture.
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Any, Iterable, Iterator, Sequence
from urllib.parse import unquote, urlparse
import argparse
import csv
import hashlib
import heapq
import json
import math
import random
import sys
import xml.etree.ElementTree as ET

try:  # Script execution from this directory.
    from common import atomic_write_json, load_config, sha256_file
except ImportError:  # Package-style import in tests or another module.
    from .common import atomic_write_json, load_config, sha256_file


Vec3 = tuple[float, float, float]
Pose4 = tuple[float, float, float, float]
Matrix4 = tuple[tuple[float, float, float, float], ...]


class SamplingError(RuntimeError):
    """Raised when the audited scene cannot produce a safe pilot plan."""


@dataclass(frozen=True)
class AABB:
    name: str
    kind: str
    lower: Vec3
    upper: Vec3
    source: str

    @property
    def centre_xy(self) -> tuple[float, float]:
        return ((self.lower[0] + self.upper[0]) / 2, (self.lower[1] + self.upper[1]) / 2)

    @property
    def half_xy(self) -> tuple[float, float]:
        return ((self.upper[0] - self.lower[0]) / 2, (self.upper[1] - self.lower[1]) / 2)


@dataclass(frozen=True)
class Human:
    human_id: str
    target_uid: str
    room: str
    pose_type: str
    support: str
    centre: Vec3
    bounds: AABB


@dataclass(frozen=True)
class PilotAnchor:
    goal_name: str
    sensor_xy: tuple[float, float]
    yaw_rad: float
    height_mode: str
    target_id: str | None = None
    fixed_sensor_z: float | None = None
    rationale: str = ""


# These are deterministic seeds audited against MA_HumanScene_2026-11-13.
# Every seed is rechecked against the parsed world, current config, and current
# UAV SDF before it can enter the returned plan.  A parameter search is used if
# an audited seed ceases to be valid.
PILOT_ANCHORS: dict[str, PilotAnchor] = {
    "standing_focus": PilotAnchor(
        "standing_focus", (-7.648, -3.764), -math.pi, "minimum",
        "human_r00_007", rationale="room_0 floor standing figure; isolated frontal view",
    ),
    "seated_focus": PilotAnchor(
        "seated_focus", (-4.409, -3.184), 0.0, "target_centre",
        "human_r01_001", rationale="room_1 seated figure on cabinet",
    ),
    "squatting_focus": PilotAnchor(
        "squatting_focus", (-1.969, -5.233), -2.2689, "minimum",
        "human_r02_008", rationale="room_2 floor squatting figure",
    ),
    "lying_back_focus": PilotAnchor(
        "lying_back_focus", (-5.162, -3.313), 0.3491, "minimum",
        "human_r01_010", rationale="room_1 floor supine figure",
    ),
    "lying_side_focus": PilotAnchor(
        "lying_side_focus", (0.245, 5.745), math.pi, "minimum",
        "human_r07_008", rationale="central corridor view through the room_7 doorway",
    ),
    "lying_diagonal_focus": PilotAnchor(
        "lying_diagonal_focus", (-1.650, 3.522), -math.pi, "minimum",
        "human_r07_007", rationale="room_7 floor diagonal-lying figure from open floor",
    ),
    "multiple_people": PilotAnchor(
        "multiple_people", (4.4, 3.8), math.pi / 2, "minimum",
        rationale="upper-right corridor view through room_14 doorway",
    ),
    "partial_occlusion": PilotAnchor(
        "partial_occlusion", (8.394, -6.029), math.pi / 2, "target_centre",
        "human_r09_006", rationale="room_9 target partly screened by sofa",
    ),
    "fully_occluded_target": PilotAnchor(
        "fully_occluded_target", (1.0, -4.4), math.pi, "minimum",
        "human_r02_009", rationale="room_2 target behind solid section of wall_0",
    ),
    "negative": PilotAnchor(
        "negative", (-9.65, -4.15), -math.pi, "fixed", fixed_sensor_z=0.50,
        rationale="west perimeter view with no human AABB in the camera frustum",
    ),
}


def _numbers(text: str | None, count: int = 6) -> list[float]:
    values = [float(value) for value in (text or "").split()]
    if len(values) > count:
        raise SamplingError(f"Expected at most {count} pose values, got {values}")
    return values + [0.0] * (count - len(values))


def _pose_matrix(text: str | None) -> Matrix4:
    x, y, z, roll, pitch, yaw = _numbers(text)
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return (
        (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, x),
        (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, y),
        (-sp, cp * sr, cp * cr, z),
        (0.0, 0.0, 0.0, 1.0),
    )


def _matmul(left: Matrix4, right: Matrix4) -> Matrix4:
    return tuple(
        tuple(sum(left[row][k] * right[k][column] for k in range(4)) for column in range(4))
        for row in range(4)
    )


def _transform(matrix: Matrix4, point: Vec3) -> Vec3:
    vector = (*point, 1.0)
    return tuple(sum(matrix[row][k] * vector[k] for k in range(4)) for row in range(3))  # type: ignore[return-value]


def _box_corners(lower: Vec3, upper: Vec3) -> list[Vec3]:
    return [
        (x, y, z)
        for x in (lower[0], upper[0])
        for y in (lower[1], upper[1])
        for z in (lower[2], upper[2])
    ]


def _bounds(points: Iterable[Vec3]) -> tuple[Vec3, Vec3]:
    values = list(points)
    if not values:
        raise SamplingError("Cannot calculate an empty geometry bound")
    return (
        tuple(min(point[axis] for point in values) for axis in range(3)),  # type: ignore[arg-type]
        tuple(max(point[axis] for point in values) for axis in range(3)),  # type: ignore[arg-type]
    )


def _normalise_angle(value: float) -> float:
    return math.atan2(math.sin(value), math.cos(value))


def _rpy_rotation(rpy: Sequence[float]) -> tuple[tuple[float, float, float], ...]:
    roll, pitch, yaw = (float(value) for value in rpy)
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return (
        (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
        (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
        (-sp, cp * sr, cp * cr),
    )


def _rotation_difference_deg(
    first: Sequence[Sequence[float]], second: Sequence[Sequence[float]]
) -> float:
    trace = sum(
        sum(float(first[row][index]) * float(second[row][index]) for row in range(3))
        for index in range(3)
    )
    return math.degrees(math.acos(max(-1.0, min(1.0, (trace - 1.0) / 2.0))))


def _hash_json(value: Any) -> str:
    payload = json.dumps(value, sort_keys=True, separators=(",", ":")).encode("utf-8")
    return hashlib.sha256(payload).hexdigest()


class CameraPoseSampler:
    """Parse the deployed scene and produce a validated ten-pose pilot plan."""

    def __init__(
        self,
        config_path: Path | str | None = None,
        world_path: Path | str | None = None,
    ) -> None:
        self.config_path = Path(config_path or Path(__file__).with_name("config.yaml")).resolve()
        self.config = load_config(self.config_path)
        self.scene_root = Path(self.config["paths"]["scene_root"]).resolve()
        self.source_world_path = Path(self.config["paths"]["source_world"]).resolve()
        preferred_runtime = self.scene_root / ".runtime" / "world_120.sdf"
        self.world_path = Path(world_path).resolve() if world_path else (
            preferred_runtime if preferred_runtime.is_file() else self.source_world_path
        )
        self.layout_path = Path(self.config["paths"]["layout_json"]).resolve()
        self.uav_sdf_path = Path(self.config["paths"]["uav_sdf"]).resolve()
        for required in (
            self.config_path,
            self.scene_root,
            self.source_world_path,
            self.world_path,
            self.layout_path,
            self.uav_sdf_path,
        ):
            if not required.exists():
                raise SamplingError(f"Required sampler input is absent: {required}")

        self.camera = self.config["camera"]
        self.geometry = self.config["uav_geometry"]
        self.sampling = self.config["sampling"]
        self.capture = self.config["capture"]
        self.world_tree = ET.parse(self.world_path)
        self.world = self.world_tree.getroot().find("world")
        if self.world is None:
            raise SamplingError(f"No <world> in {self.world_path}")
        if self.world.get("name") != self.config["world"]["name"]:
            raise SamplingError(
                f"Configured world {self.config['world']['name']!r} does not match {self.world.get('name')!r}"
            )

        self.humans = self._load_humans()
        self.human_by_id = {human.human_id: human for human in self.humans}
        self.uav_audit = self._audit_uav_sdf()
        self.spawns = self._load_spawns()
        self.obstacles, self.geometry_audit = self._load_obstacles()
        self.body_size = tuple(float(value) for value in self.geometry["collision_box_size_m"])
        self.body_half_xy = (
            self.body_size[0] / 2 + float(self.geometry["horizontal_safety_margin_m"]),
            self.body_size[1] / 2 + float(self.geometry["horizontal_safety_margin_m"]),
        )
        self.body_half_z = self.body_size[2] / 2 + float(self.geometry["vertical_safety_margin_m"])
        self.xy_bounds = tuple(float(value) for value in self.geometry["world_xy_bounds_m"])
        self.min_body_z = float(self.geometry["min_body_z_m"])
        self.max_body_z = float(self.geometry["max_body_z_m"])
        self.transit_z = self.max_body_z
        self.grid_resolution = float(self.geometry["path_grid_resolution_m"])
        self.path_sample_resolution = float(self.geometry["path_sample_resolution_m"])

        if not (0 < self.grid_resolution <= 0.25):
            raise SamplingError("path_grid_resolution_m must be in (0, 0.25] for one-metre doors")
        if not (0 < self.path_sample_resolution <= 0.10):
            raise SamplingError("path_sample_resolution_m must be in (0, 0.10]")
        if self.min_body_z > self.max_body_z:
            raise SamplingError("min_body_z_m exceeds max_body_z_m")

    # ---------- Input parsing ----------

    def _load_humans(self) -> list[Human]:
        layout = json.loads(self.layout_path.read_text(encoding="utf-8"))
        rows = layout.get("people")
        if not isinstance(rows, list) or len(rows) != int(self.config["world"]["expected_humans"]):
            raise SamplingError("Layout does not contain the configured 120 people")
        people: list[Human] = []
        for row in rows:
            bounds = tuple(float(value) for value in row["box_m"])
            if len(bounds) != 6 or any(not math.isfinite(value) for value in bounds):
                raise SamplingError(f"Invalid human bounds for {row.get('human_id')}")
            name = str(row["human_id"])
            people.append(
                Human(
                    human_id=name,
                    target_uid=str(row.get("target_uid", "")),
                    room=str(row["room"]),
                    pose_type=str(row["pose_type"]),
                    support=str(row["support"]),
                    centre=tuple(float(value) for value in row["centre_world_m"]),  # type: ignore[arg-type]
                    bounds=AABB(
                        name=name,
                        kind="human",
                        lower=(bounds[0], bounds[1], bounds[2]),
                        upper=(bounds[3], bounds[4], bounds[5]),
                        source=str(self.layout_path),
                    ),
                )
            )
        if len({person.human_id for person in people}) != len(people):
            raise SamplingError("Layout human IDs are not unique")

        world_ids = {
            model.get("name")
            for model in self.world.findall("model")
            if (model.get("name") or "").startswith("human_")
        }
        if world_ids != {person.human_id for person in people}:
            raise SamplingError("Runtime world and layout human ID sets differ")
        return sorted(people, key=lambda person: person.human_id)

    def _audit_uav_sdf(self) -> dict[str, Any]:
        root = ET.parse(self.uav_sdf_path).getroot()
        model = root.find("model")
        if model is None:
            raise SamplingError(f"No UAV model in {self.uav_sdf_path}")
        base = next((link for link in model.findall("link") if link.get("name") == "base_link"), None)
        if base is None:
            raise SamplingError("UAV SDF has no base_link")
        collision = base.find("collision")
        size_text = collision.findtext("geometry/box/size") if collision is not None else None
        if not size_text:
            raise SamplingError("UAV base collision is not a box")
        actual_size = tuple(float(value) for value in size_text.split())
        configured_size = tuple(float(value) for value in self.geometry["collision_box_size_m"])
        if len(actual_size) != 3 or any(abs(a - b) > 1e-9 for a, b in zip(actual_size, configured_size)):
            raise SamplingError(
                f"Configured UAV collision box {configured_size} differs from SDF {actual_size}"
            )
        rgb = next(
            (sensor for sensor in base.findall("sensor") if sensor.get("name") == "rgbcam"),
            None,
        )
        if rgb is None:
            raise SamplingError("Current UAV SDF has no base_link/rgbcam")
        current_pose = _numbers(rgb.findtext("pose"))
        configured_offset = [
            *[float(value) for value in self.camera["body_to_sensor_xyz_m"]],
            *[float(value) for value in self.camera["body_to_sensor_rpy_rad"]],
        ]
        if any(abs(current_pose[index] - configured_offset[index]) > 1e-9 for index in (0, 1, 2)):
            raise SamplingError("Derived camera translation no longer matches the current UAV camera translation")
        if any(abs(float(value)) > 1e-12 for value in self.camera["body_to_sensor_rpy_rad"]):
            raise SamplingError("Training camera roll/pitch/yaw relative to the body must all be zero")
        current_rotation = _rpy_rotation(current_pose[3:6])
        training_rotation = _rpy_rotation(self.camera["body_to_sensor_rpy_rad"])
        return {
            "model_name": model.get("name"),
            "collision_box_size_m": list(actual_size),
            "current_rgbcam_pose_xyz_rpy": current_pose,
            "current_rgbcam_downward_pitch_rad": current_pose[4],
            "current_rgbcam_downward_pitch_deg": math.degrees(current_pose[4]),
            "current_rgbcam_body_to_sensor_rotation": current_rotation,
            "training_body_to_sensor_rotation": training_rotation,
            "current_rgbcam_rotation_difference_deg": _rotation_difference_deg(
                training_rotation, current_rotation
            ),
            "alignment_comparison_method": "SO(3) relative rotation angle with the shared sensor-to-optical transform",
            "derived_horizontal_sensor_rpy_rad": [0.0, 0.0, 0.0],
        }

    def _load_spawns(self) -> list[dict[str, Any]]:
        spawns: list[dict[str, Any]] = []
        for frame in self.world.findall("frame"):
            name = frame.get("name") or ""
            if not name.startswith("drone_spawn_"):
                continue
            values = _numbers(frame.findtext("pose"))
            spawns.append(
                {
                    "name": name,
                    "body_pose": [values[0], values[1], values[2], values[5]],
                    "floor_clearance_m": values[2] - self.body_size_from_config()[2] / 2,
                }
            )
        if not spawns:
            raise SamplingError("No audited drone_spawn_* frames were found")
        return sorted(spawns, key=lambda item: item["name"])

    def body_size_from_config(self) -> tuple[float, float, float]:
        size = tuple(float(value) for value in self.geometry["collision_box_size_m"])
        if len(size) != 3:
            raise SamplingError("collision_box_size_m must have three values")
        return size  # type: ignore[return-value]

    @staticmethod
    def _reject_relative_pose(element: ET.Element, context: str) -> None:
        pose = element.find("pose")
        if pose is not None and pose.get("relative_to"):
            raise SamplingError(f"Unsupported relative_to pose in {context}")

    def _resolve_uri(self, uri: str, base: Path, model_roots: Sequence[Path]) -> Path:
        if uri.startswith("file://"):
            parsed = urlparse(uri)
            return Path(unquote(parsed.path)).resolve()
        if uri.startswith("model://"):
            relative = uri[len("model://") :]
            model_name, _, remainder = relative.partition("/")
            for root in model_roots:
                candidate = root / model_name / remainder
                if candidate.exists():
                    return candidate.resolve()
            raise SamplingError(f"Cannot resolve model URI {uri!r} in {model_roots}")
        candidate = Path(unquote(uri))
        return (candidate if candidate.is_absolute() else base / candidate).resolve()

    @staticmethod
    def _obj_bounds(path: Path) -> tuple[Vec3, Vec3]:
        vertices: list[Vec3] = []
        with path.open(encoding="utf-8", errors="ignore") as handle:
            for line in handle:
                if not line.startswith("v "):
                    continue
                parts = line.split()
                if len(parts) >= 4:
                    vertices.append((float(parts[1]), float(parts[2]), float(parts[3])))
        if not vertices:
            raise SamplingError(f"OBJ collision mesh has no vertices: {path}")
        return _bounds(vertices)

    def _geometry_bounds(
        self,
        geometry: ET.Element,
        base: Path,
        model_roots: Sequence[Path],
    ) -> tuple[Vec3, Vec3, str]:
        box = geometry.find("box")
        if box is not None:
            size = tuple(float(value) for value in (box.findtext("size") or "").split())
            if len(size) != 3:
                raise SamplingError("Box collision has invalid size")
            return (
                (-size[0] / 2, -size[1] / 2, -size[2] / 2),
                (size[0] / 2, size[1] / 2, size[2] / 2),
                "box",
            )
        cylinder = geometry.find("cylinder")
        if cylinder is not None:
            radius = float(cylinder.findtext("radius") or "nan")
            length = float(cylinder.findtext("length") or "nan")
            return ((-radius, -radius, -length / 2), (radius, radius, length / 2), "cylinder_aabb")
        sphere = geometry.find("sphere")
        if sphere is not None:
            radius = float(sphere.findtext("radius") or "nan")
            return ((-radius, -radius, -radius), (radius, radius, radius), "sphere_aabb")
        mesh = geometry.find("mesh")
        if mesh is not None:
            uri = mesh.findtext("uri")
            if not uri:
                raise SamplingError("Mesh collision has no URI")
            path = self._resolve_uri(uri, base, model_roots)
            if path.suffix.lower() != ".obj":
                raise SamplingError(
                    f"Collision mesh {path} is not OBJ; refusing an unverified bound"
                )
            lower, upper = self._obj_bounds(path)
            scale = tuple(float(value) for value in (mesh.findtext("scale") or "1 1 1").split())
            if len(scale) != 3 or any(value <= 0 for value in scale):
                raise SamplingError(f"Invalid mesh scale for {path}: {scale}")
            return (
                tuple(lower[index] * scale[index] for index in range(3)),  # type: ignore[arg-type]
                tuple(upper[index] * scale[index] for index in range(3)),  # type: ignore[arg-type]
                f"obj_aabb:{path}",
            )
        raise SamplingError("Unsupported collision geometry; refusing to omit an obstacle")

    def _append_model_collisions(
        self,
        destination: list[AABB],
        *,
        instance_name: str,
        kind: str,
        model: ET.Element,
        model_transform: Matrix4,
        model_path: Path,
        model_roots: Sequence[Path],
    ) -> list[str]:
        geometry_types: list[str] = []
        self._reject_relative_pose(model, f"model {instance_name}")
        for link in model.findall("link"):
            self._reject_relative_pose(link, f"link in {instance_name}")
            link_transform = _matmul(model_transform, _pose_matrix(link.findtext("pose")))
            for collision in link.findall("collision"):
                self._reject_relative_pose(collision, f"collision in {instance_name}")
                geometry = collision.find("geometry")
                if geometry is None:
                    raise SamplingError(f"Collision without geometry in {instance_name}")
                lower, upper, geometry_type = self._geometry_bounds(
                    geometry, model_path.parent, model_roots
                )
                transform = _matmul(link_transform, _pose_matrix(collision.findtext("pose")))
                world_lower, world_upper = _bounds(
                    _transform(transform, point) for point in _box_corners(lower, upper)
                )
                collision_name = collision.get("name") or "unnamed_collision"
                destination.append(
                    AABB(
                        name=instance_name,
                        kind=kind,
                        lower=world_lower,
                        upper=world_upper,
                        source=f"{model_path}#{link.get('name')}::{collision_name}",
                    )
                )
                geometry_types.append(geometry_type)
        return geometry_types

    def _load_obstacles(self) -> tuple[list[AABB], dict[str, Any]]:
        obstacles: list[AABB] = []
        model_roots = [
            self.scene_root / ".runtime" / "models",
            self.scene_root / "models",
        ]
        geometry_types: list[str] = []
        inline_models = 0
        furniture_instances = 0
        for model in self.world.findall("model"):
            name = model.get("name") or ""
            if name.startswith("human_") or name == self.camera["rig_model_name"]:
                continue
            inline_models += 1
            model_transform = _pose_matrix(model.findtext("pose"))
            geometry_types.extend(
                self._append_model_collisions(
                    obstacles,
                    instance_name=name,
                    kind="floor" if name == "floor" else "structure",
                    model=model,
                    model_transform=model_transform,
                    model_path=self.world_path,
                    model_roots=model_roots,
                )
            )
        for include in self.world.findall("include"):
            name = include.findtext("name") or "unnamed_include"
            uri = include.findtext("uri")
            if not uri:
                raise SamplingError(f"Include {name} has no URI")
            resolved = self._resolve_uri(uri, self.world_path.parent, model_roots)
            model_path = resolved / "model.sdf" if resolved.is_dir() else resolved
            if not model_path.is_file():
                raise SamplingError(f"No model.sdf for included obstacle {name}: {resolved}")
            model = ET.parse(model_path).getroot().find("model")
            if model is None:
                raise SamplingError(f"No model element in {model_path}")
            furniture_instances += 1
            transform = _matmul(_pose_matrix(include.findtext("pose")), _pose_matrix(model.findtext("pose")))
            geometry_types.extend(
                self._append_model_collisions(
                    obstacles,
                    instance_name=name,
                    kind="furniture",
                    model=model,
                    model_transform=transform,
                    model_path=model_path,
                    model_roots=model_roots,
                )
            )
        obstacles.extend(human.bounds for human in self.humans)
        if furniture_instances != 40:
            raise SamplingError(f"Expected 40 furniture includes, parsed {furniture_instances}")
        return obstacles, {
            "world_used": str(self.world_path),
            "world_sha256": sha256_file(self.world_path),
            "source_world_sha256": sha256_file(self.source_world_path),
            "inline_nonhuman_models": inline_models,
            "furniture_instances": furniture_instances,
            "human_aabbs": len(self.humans),
            "collision_aabbs": len(obstacles) - len(self.humans),
            "geometry_types": sorted(set(geometry_types)),
            "mesh_collision_policy": "exact OBJ vertex bounds, transformed to conservative world AABB",
        }

    # ---------- Collision and route checks ----------

    def _body_pose_from_sensor(self, sensor_pose: Pose4) -> Pose4:
        x, y, z, yaw = sensor_pose
        offset = [float(value) for value in self.camera["body_to_sensor_xyz_m"]]
        dx = math.cos(yaw) * offset[0] - math.sin(yaw) * offset[1]
        dy = math.sin(yaw) * offset[0] + math.cos(yaw) * offset[1]
        return (x - dx, y - dy, z - offset[2], _normalise_angle(yaw))

    def _body_intersects(self, body_pose: Pose4, obstacle: AABB) -> bool:
        x, y, z, yaw = body_pose
        if z + self.body_half_z < obstacle.lower[2] or z - self.body_half_z > obstacle.upper[2]:
            return False
        obstacle_centre = obstacle.centre_xy
        obstacle_half = obstacle.half_xy
        difference = (obstacle_centre[0] - x, obstacle_centre[1] - y)
        axis_u = (math.cos(yaw), math.sin(yaw))
        axis_v = (-math.sin(yaw), math.cos(yaw))
        axes = ((1.0, 0.0), (0.0, 1.0), axis_u, axis_v)
        for axis in axes:
            separation = abs(difference[0] * axis[0] + difference[1] * axis[1])
            body_projection = (
                self.body_half_xy[0] * abs(axis_u[0] * axis[0] + axis_u[1] * axis[1])
                + self.body_half_xy[1] * abs(axis_v[0] * axis[0] + axis_v[1] * axis[1])
            )
            obstacle_projection = obstacle_half[0] * abs(axis[0]) + obstacle_half[1] * abs(axis[1])
            if separation > body_projection + obstacle_projection:
                return False
        return True

    def _collision_names(
        self,
        body_pose: Pose4,
        *,
        ignore_names: frozenset[str] = frozenset(),
        ignore_floor: bool = False,
    ) -> list[str]:
        x, y, z, _ = body_pose
        xmin, xmax, ymin, ymax = self.xy_bounds
        collisions: set[str] = set()
        if not (xmin <= x <= xmax and ymin <= y <= ymax):
            collisions.add("configured_world_xy_bounds")
        if not (self.min_body_z <= z <= self.max_body_z):
            collisions.add("configured_body_z_policy")
        for obstacle in self.obstacles:
            if obstacle.name in ignore_names or (ignore_floor and obstacle.kind == "floor"):
                continue
            if self._body_intersects(body_pose, obstacle):
                collisions.add(obstacle.name)
        return sorted(collisions)

    def _vertical_shaft_collisions(
        self,
        x: float,
        y: float,
        yaw: float,
        z_start: float,
        z_end: float,
        *,
        ignore_floor: bool = False,
        enforce_z_policy: bool = True,
    ) -> list[str]:
        low, high = sorted((z_start, z_end))
        samples = max(1, math.ceil((high - low) / self.path_sample_resolution))
        found: set[str] = set()
        for index in range(samples + 1):
            z = low + (high - low) * index / samples
            pose = (x, y, z, yaw)
            if enforce_z_policy:
                found.update(self._collision_names(pose, ignore_floor=ignore_floor))
            else:
                # The supplied spawn z=0.06 m has only 5 mm physical floor
                # clearance, so the inherited takeoff segment cannot satisfy
                # the new 30 mm vertical margin.  Keep the real body volume and
                # horizontal margin, ignore only the floor and z policy.
                for obstacle in self.obstacles:
                    if ignore_floor and obstacle.kind == "floor":
                        continue
                    if self._body_intersects(pose, obstacle):
                        found.add(obstacle.name)
        return sorted(found)

    def _grid_points(self) -> tuple[list[float], list[float]]:
        xmin, xmax, ymin, ymax = self.xy_bounds
        nx = int(math.floor((xmax - xmin) / self.grid_resolution)) + 1
        ny = int(math.floor((ymax - ymin) / self.grid_resolution)) + 1
        return (
            [xmin + index * self.grid_resolution for index in range(nx)],
            [ymin + index * self.grid_resolution for index in range(ny)],
        )

    def _segment_clear(
        self,
        start: tuple[float, float],
        end: tuple[float, float],
        yaw: float,
        z: float,
    ) -> bool:
        distance = math.dist(start, end)
        steps = max(1, math.ceil(distance / self.path_sample_resolution))
        for index in range(steps + 1):
            fraction = index / steps
            pose = (
                start[0] + (end[0] - start[0]) * fraction,
                start[1] + (end[1] - start[1]) * fraction,
                z,
                yaw,
            )
            if self._collision_names(pose):
                return False
        return True

    def _astar(
        self,
        start: tuple[float, float],
        goal: tuple[float, float],
        yaw: float,
        *,
        grid: tuple[list[float], list[float]] | None = None,
        blocked_cache: dict[tuple[int, int], bool] | None = None,
    ) -> tuple[list[tuple[float, float]], int] | None:
        xs, ys = grid if grid is not None else self._grid_points()
        # All spawn searches for one goal use the same body yaw and transit
        # height.  Sharing this exact collision cache avoids recomputing the
        # full UAV-volume test for every grid node once per spawn.
        collision_cache = blocked_cache if blocked_cache is not None else {}

        def blocked(node: tuple[int, int]) -> bool:
            if node not in collision_cache:
                collision_cache[node] = bool(
                    self._collision_names((xs[node[0]], ys[node[1]], self.transit_z, yaw))
                )
            return collision_cache[node]

        def nearest(point: tuple[float, float]) -> tuple[int, int] | None:
            raw = (
                round((point[0] - xs[0]) / self.grid_resolution),
                round((point[1] - ys[0]) / self.grid_resolution),
            )
            candidates: list[tuple[float, tuple[int, int]]] = []
            for radius in range(0, 4):
                for di in range(-radius, radius + 1):
                    for dj in range(-radius, radius + 1):
                        node = (raw[0] + di, raw[1] + dj)
                        if not (0 <= node[0] < len(xs) and 0 <= node[1] < len(ys)):
                            continue
                        if blocked(node):
                            continue
                        xy = (xs[node[0]], ys[node[1]])
                        if self._segment_clear(point, xy, yaw, self.transit_z):
                            candidates.append((math.dist(point, xy), node))
                if candidates:
                    return min(candidates)[1]
            return None

        start_node, goal_node = nearest(start), nearest(goal)
        if start_node is None or goal_node is None:
            return None
        directions = (
            (-1, 0, 1.0),
            (1, 0, 1.0),
            (0, -1, 1.0),
            (0, 1, 1.0),
            (-1, -1, math.sqrt(2)),
            (-1, 1, math.sqrt(2)),
            (1, -1, math.sqrt(2)),
            (1, 1, math.sqrt(2)),
        )
        queue: list[tuple[float, float, tuple[int, int]]] = [(0.0, 0.0, start_node)]
        cost = {start_node: 0.0}
        previous: dict[tuple[int, int], tuple[int, int] | None] = {start_node: None}
        expanded = 0
        while queue:
            _, queued_cost, current = heapq.heappop(queue)
            if queued_cost > cost.get(current, math.inf) + 1e-12:
                continue
            expanded += 1
            if current == goal_node:
                break
            for di, dj, step_factor in directions:
                neighbour = (current[0] + di, current[1] + dj)
                if not (0 <= neighbour[0] < len(xs) and 0 <= neighbour[1] < len(ys)):
                    continue
                if blocked(neighbour):
                    continue
                if di and dj and (
                    blocked((current[0] + di, current[1]))
                    or blocked((current[0], current[1] + dj))
                ):
                    continue
                new_cost = cost[current] + step_factor * self.grid_resolution
                if new_cost >= cost.get(neighbour, math.inf):
                    continue
                cost[neighbour] = new_cost
                previous[neighbour] = current
                heuristic = math.hypot(neighbour[0] - goal_node[0], neighbour[1] - goal_node[1])
                heapq.heappush(
                    queue,
                    (new_cost + heuristic * self.grid_resolution, new_cost, neighbour),
                )
        if goal_node not in previous:
            return None
        nodes: list[tuple[int, int]] = []
        current: tuple[int, int] | None = goal_node
        while current is not None:
            nodes.append(current)
            current = previous[current]
        nodes.reverse()
        points = [start]
        points.extend((xs[node[0]], ys[node[1]]) for node in nodes)
        points.append(goal)

        # Greedy line-of-sight simplification.  Every retained segment is then
        # sampled again at <= path_sample_resolution_m.
        simplified = [points[0]]
        anchor_index = 0
        while anchor_index < len(points) - 1:
            next_index = len(points) - 1
            while next_index > anchor_index + 1 and not self._segment_clear(
                points[anchor_index], points[next_index], yaw, self.transit_z
            ):
                next_index -= 1
            simplified.append(points[next_index])
            anchor_index = next_index
        if any(
            not self._segment_clear(left, right, yaw, self.transit_z)
            for left, right in zip(simplified, simplified[1:])
        ):
            raise SamplingError("Internal error: simplified A* path failed continuous validation")
        return simplified, expanded

    def _reachability(self, body_pose: Pose4) -> dict[str, Any]:
        goal_xy = (body_pose[0], body_pose[1])
        goal_shaft = self._vertical_shaft_collisions(
            body_pose[0], body_pose[1], body_pose[3], body_pose[2], self.transit_z
        )
        routes: list[dict[str, Any]] = []
        grid = self._grid_points()
        blocked_cache: dict[tuple[int, int], bool] = {}
        for spawn in self.spawns:
            spawn_pose = spawn["body_pose"]
            takeoff_collisions = self._vertical_shaft_collisions(
                float(spawn_pose[0]),
                float(spawn_pose[1]),
                body_pose[3],
                max(float(spawn_pose[2]), self.body_size[2] / 2 + 1e-6),
                self.transit_z,
                ignore_floor=True,
                enforce_z_policy=False,
            )
            result = None if takeoff_collisions else self._astar(
                (float(spawn_pose[0]), float(spawn_pose[1])), goal_xy, body_pose[3],
                grid=grid, blocked_cache=blocked_cache,
            )
            if result is None or goal_shaft:
                routes.append(
                    {
                        "spawn": spawn["name"],
                        "reachable": False,
                        "takeoff_collisions": takeoff_collisions,
                        "goal_vertical_shaft_collisions": goal_shaft,
                    }
                )
                continue
            path_xy, expanded = result
            route_length = sum(math.dist(a, b) for a, b in zip(path_xy, path_xy[1:]))
            waypoints = [[path_xy[0][0], path_xy[0][1], self.transit_z, body_pose[3]]]
            waypoints.extend([x, y, self.transit_z, body_pose[3]] for x, y in path_xy[1:])
            waypoints.append([body_pose[0], body_pose[1], body_pose[2], body_pose[3]])
            routes.append(
                {
                    "spawn": spawn["name"],
                    "reachable": True,
                    "route_length_m": route_length + abs(self.transit_z - body_pose[2]),
                    "horizontal_route_length_m": route_length,
                    "transit_z_m": self.transit_z,
                    "expanded_astar_nodes": expanded,
                    "waypoints_body_xyzyaw": waypoints,
                    "takeoff_collisions": [],
                    "goal_vertical_shaft_collisions": [],
                }
            )
        successful = [route for route in routes if route["reachable"]]
        selected = min(successful, key=lambda route: route["route_length_m"]) if successful else None
        return {
            "status": "geometry_path_validated" if selected else "unreachable",
            "reachable": selected is not None,
            "selected_route": selected,
            "all_spawn_results": routes,
            "method": "2D A* at configured max body z plus checked vertical takeoff/descent shafts",
            "grid_resolution_m": self.grid_resolution,
            "continuous_segment_sample_resolution_m": self.path_sample_resolution,
            "route_yaw_policy": "goal yaw held constant for the conservative collision test",
            "flight_executed": False,
        }

    # ---------- Frustum and coarse occlusion hints ----------

    def _camera_coordinates(self, sensor_pose: Pose4, point: Vec3) -> Vec3:
        dx, dy, dz = point[0] - sensor_pose[0], point[1] - sensor_pose[1], point[2] - sensor_pose[2]
        yaw = sensor_pose[3]
        # Gazebo camera coordinates: +X forward, +Y left, +Z up.
        return (
            dx * math.cos(yaw) + dy * math.sin(yaw),
            -dx * math.sin(yaw) + dy * math.cos(yaw),
            dz,
        )

    def _point_in_frustum(self, sensor_pose: Pose4, point: Vec3) -> bool:
        forward, left, up = self._camera_coordinates(sensor_pose, point)
        near_clip = float(self.camera["near_clip_m"])
        far_clip = float(self.camera["far_clip_m"])
        if not (near_clip <= forward <= far_clip):
            return False
        tan_h = math.tan(float(self.camera["horizontal_fov_rad"]) / 2)
        tan_v = math.tan(float(self.camera["vertical_fov_rad"]) / 2)
        return abs(left) <= forward * tan_h and abs(up) <= forward * tan_v

    @staticmethod
    def _ray_aabb_fraction(start: Vec3, end: Vec3, obstacle: AABB) -> float | None:
        direction = tuple(end[index] - start[index] for index in range(3))
        near, far = 0.0, 1.0
        for axis in range(3):
            if abs(direction[axis]) < 1e-12:
                if not (obstacle.lower[axis] <= start[axis] <= obstacle.upper[axis]):
                    return None
                continue
            first = (obstacle.lower[axis] - start[axis]) / direction[axis]
            second = (obstacle.upper[axis] - start[axis]) / direction[axis]
            near = max(near, min(first, second))
            far = min(far, max(first, second))
            if near > far:
                return None
        return near if 1e-6 < near < 0.995 else None

    def _first_ray_blocker(self, sensor: Vec3, point: Vec3, target_id: str) -> str | None:
        hits: list[tuple[float, str]] = []
        for obstacle in self.obstacles:
            if obstacle.name == target_id or obstacle.kind == "floor":
                continue
            fraction = self._ray_aabb_fraction(sensor, point, obstacle)
            if fraction is not None:
                hits.append((fraction, obstacle.name))
        return min(hits)[1] if hits else None

    def _project_aabb(self, sensor_pose: Pose4, human: Human) -> dict[str, Any] | None:
        intrinsics = self.camera["intrinsics"]
        fx = float(intrinsics["fx"])
        fy = float(intrinsics["fy"])
        cx = float(intrinsics["cx"])
        cy = float(intrinsics["cy"])
        pixels: list[tuple[float, float]] = []
        for point in _box_corners(human.bounds.lower, human.bounds.upper):
            forward, left, up = self._camera_coordinates(sensor_pose, point)
            if forward <= 1e-6:
                continue
            # Gazebo (+X forward,+Y left,+Z up) -> optical
            # (x right,y down,z forward) = (-Y,-Z,+X).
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
        }

    def _visibility_hint(self, sensor_pose: Pose4, human: Human) -> dict[str, Any]:
        points = _box_corners(human.bounds.lower, human.bounds.upper) + [human.centre]
        in_frustum = [point for point in points if self._point_in_frustum(sensor_pose, point)]
        projection = self._project_aabb(sensor_pose, human)
        if not in_frustum and not (projection and projection["intersects_image"]):
            return {"status": "out_of_fov", "sample_points_in_fov": 0, "clear_sample_rays": 0}
        ray_results = [
            self._first_ray_blocker(sensor_pose[:3], point, human.human_id)
            for point in in_frustum
        ]
        clear = sum(blocker is None for blocker in ray_results)
        if not in_frustum or clear == 0:
            status = "fully_occluded"
        elif clear < len(ray_results):
            status = "partially_occluded"
        else:
            status = "visible"
        if projection and projection["truncated_hint"] and status in {"visible", "partially_occluded"}:
            rendered_status = "truncated"
        else:
            rendered_status = status
        return {
            "status": rendered_status,
            "occlusion_status_before_truncation": status,
            "sample_points_in_fov": len(in_frustum),
            "clear_sample_rays": clear,
            "blocked_sample_rays": len(ray_results) - clear,
            "first_blockers": sorted({blocker for blocker in ray_results if blocker}),
            "projection": projection,
            "method": "centre plus eight AABB-corner rays against conservative collision AABBs",
            "authoritative": False,
        }

    def _scene_visibility(self, sensor_pose: Pose4) -> list[dict[str, Any]]:
        results: list[dict[str, Any]] = []
        for human in self.humans:
            hint = self._visibility_hint(sensor_pose, human)
            if hint["status"] == "out_of_fov":
                continue
            results.append(
                {
                    "human_id": human.human_id,
                    "room": human.room,
                    "pose_type": human.pose_type,
                    "support": human.support,
                    **hint,
                }
            )
        return results

    def _early_goal_rejection(
        self,
        goal: dict[str, Any],
        target: Human | None,
        sensor_pose: Pose4,
    ) -> str | None:
        """Return an exact target-local rejection, or defer to the full check.

        The complete scene visibility pass is relatively expensive because
        every in-frustum human ray is tested against every collision AABB.
        Several goal families cannot be rescued by evidence from another
        human when their requested target already fails the existing goal
        predicate.  Evaluate only that target first and reject in that case.

        Returning ``None`` never means that the candidate is accepted.  It
        only permits :meth:`_evaluate` to run the unchanged full
        ``_scene_visibility`` / ``_goal_accepts`` / reachability chain.  This
        one-way contract keeps the accepted-candidate semantics and evidence
        identical while avoiding full-scene work for provably failed poses.
        """

        kind = str(goal.get("kind", ""))
        target_local_kinds = {
            "pose",
            "clear_single_person",
            "small_target",
            "partial_occlusion",
            "fully_occluded",
        }
        if kind in target_local_kinds:
            target_visibility: list[dict[str, Any]] = []
            if target is not None:
                hint = self._visibility_hint(sensor_pose, target)
                if hint["status"] != "out_of_fov":
                    target_visibility.append(
                        {
                            "human_id": target.human_id,
                            "room": target.room,
                            "pose_type": target.pose_type,
                            "support": target.support,
                            **hint,
                        }
                    )
            accepted, reason = self._goal_accepts(goal, target, target_visibility)
            if not accepted:
                return f"target-local exact rejection: {reason}"

            if kind == "clear_single_person" and target is not None:
                # The active batch predicate requires ``len(visible_like) ==
                # 1`` and that sole entry must be this target.  Check nearby
                # people first so the common same-room conflict exits quickly,
                # then retain a deterministic distance ordering for the rest.
                # A checked second visible-like human makes that exact
                # predicate false; no later visibility record can restore a
                # length of one.  We nevertheless ask the dynamic predicate to
                # confirm the failure before taking the short circuit.
                others = sorted(
                    (human for human in self.humans if human.human_id != target.human_id),
                    key=lambda human: (
                        human.room != target.room,
                        math.dist(sensor_pose[:3], human.centre),
                        human.human_id,
                    ),
                )
                for human in others:
                    hint = self._visibility_hint(sensor_pose, human)
                    visible_like = bool(
                        hint["status"] in {"visible", "partially_occluded", "truncated"}
                        and int(hint.get("clear_sample_rays", 0)) > 0
                    )
                    if not visible_like:
                        continue
                    second_visibility = [
                        *target_visibility,
                        {
                            "human_id": human.human_id,
                            "room": human.room,
                            "pose_type": human.pose_type,
                            "support": human.support,
                            **hint,
                        },
                    ]
                    still_accepted, second_reason = self._goal_accepts(
                        goal, target, second_visibility
                    )
                    if not still_accepted:
                        return (
                            "second-visible-human exact rejection: "
                            f"{human.human_id}; {second_reason}"
                        )
                    # Defensive fallback if a future subclass changes clear
                    # semantics so two visible-like people are acceptable.
                    return None
            return None

        if kind == "negative":
            # The existing negative predicate is exactly ``len(visibility) ==
            # 0``.  Its first non-out-of-FOV human therefore proves failure;
            # a potentially valid negative still proceeds through the full
            # scene pass below.
            for human in self.humans:
                hint = self._visibility_hint(sensor_pose, human)
                if hint["status"] == "out_of_fov":
                    continue
                first_visibility = [
                    {
                        "human_id": human.human_id,
                        "room": human.room,
                        "pose_type": human.pose_type,
                        "support": human.support,
                        **hint,
                    }
                ]
                accepted, reason = self._goal_accepts(goal, target, first_visibility)
                if not accepted:
                    return f"first-visible-human exact rejection: {reason}"
                # Defensive fallback for a future subclass with a different
                # negative predicate.  It must receive the complete scene.
                return None
        return None

    # ---------- Candidate generation ----------

    def _sensor_z(self, anchor: PilotAnchor) -> float:
        offset_z = float(self.camera["body_to_sensor_xyz_m"][2])
        minimum_sensor = max(
            self.min_body_z + offset_z,
            float(self.sampling["target_sensor_height_min_m"]),
        )
        maximum_sensor = min(
            self.max_body_z + offset_z,
            float(self.sampling["target_sensor_height_max_m"]),
        )
        if minimum_sensor > maximum_sensor:
            raise SamplingError("Sensor height limits conflict with body-height limits")
        if anchor.height_mode == "minimum":
            return minimum_sensor
        if anchor.height_mode == "fixed":
            if anchor.fixed_sensor_z is None:
                raise SamplingError(f"Anchor {anchor.goal_name} has no fixed sensor height")
            return min(maximum_sensor, max(minimum_sensor, anchor.fixed_sensor_z))
        if anchor.height_mode == "target_centre":
            if not anchor.target_id or anchor.target_id not in self.human_by_id:
                raise SamplingError(f"Anchor {anchor.goal_name} target is absent")
            desired = (
                self.human_by_id[anchor.target_id].centre[2]
                + float(self.sampling["target_sensor_height_offset_m"])
            )
            return min(maximum_sensor, max(minimum_sensor, desired))
        raise SamplingError(f"Unknown anchor height mode {anchor.height_mode}")

    def _anchor_candidate(self, goal: dict[str, Any]) -> tuple[Pose4, str | None, str] | None:
        anchor = PILOT_ANCHORS.get(str(goal["name"]))
        if anchor is None:
            return None
        return (
            (anchor.sensor_xy[0], anchor.sensor_xy[1], self._sensor_z(anchor), anchor.yaw_rad),
            anchor.target_id,
            anchor.rationale,
        )

    def _anchor_variants(
        self,
        goal: dict[str, Any],
    ) -> Iterator[tuple[Pose4, str | None, str]]:
        """Yield nearby deterministic render fallbacks for an audited anchor."""

        anchor = PILOT_ANCHORS.get(str(goal["name"]))
        if anchor is None:
            return
        sensor_z = self._sensor_z(anchor)
        # Position changes come first because they preserve the audited look
        # direction and target framing.  Small yaw changes add diversity when
        # nearby translations happen to collide or lose the goal condition.
        perturbations = [
            (0.10, 0.00, 0.0),
            (-0.10, 0.00, 0.0),
            (0.00, 0.10, 0.0),
            (0.00, -0.10, 0.0),
            (0.20, 0.00, 0.0),
            (-0.20, 0.00, 0.0),
            (0.00, 0.20, 0.0),
            (0.00, -0.20, 0.0),
            (0.10, 0.10, 0.0),
            (0.10, -0.10, 0.0),
            (-0.10, 0.10, 0.0),
            (-0.10, -0.10, 0.0),
            (0.00, 0.00, math.radians(-3.0)),
            (0.00, 0.00, math.radians(3.0)),
            (0.10, 0.00, math.radians(-3.0)),
            (-0.10, 0.00, math.radians(3.0)),
        ]
        for dx, dy, dyaw in perturbations:
            yield (
                (
                    anchor.sensor_xy[0] + dx,
                    anchor.sensor_xy[1] + dy,
                    sensor_z,
                    _normalise_angle(anchor.yaw_rad + dyaw),
                ),
                anchor.target_id,
                f"nearby audited-anchor fallback ({dx:+.2f}, {dy:+.2f}, {math.degrees(dyaw):+.1f} deg)",
            )

    def _generic_candidates(
        self,
        goal: dict[str, Any],
        rng: random.Random,
    ) -> Iterator[tuple[Pose4, str | None, str]]:
        kind = str(goal["kind"])
        distances = [float(value) for value in self.sampling["distances_m"]]
        step = int(self.sampling["azimuth_step_deg"])
        azimuths = [math.radians(value) for value in range(-180, 180, step)]
        offset_z = float(self.camera["body_to_sensor_xyz_m"][2])
        minimum_sensor = max(
            self.min_body_z + offset_z,
            float(self.sampling["target_sensor_height_min_m"]),
        )
        maximum_sensor = min(
            self.max_body_z + offset_z,
            float(self.sampling["target_sensor_height_max_m"]),
        )
        targets = list(self.humans)
        if kind == "pose":
            targets = [human for human in targets if human.pose_type == goal["pose_type"]]
        elif kind == "partial_occlusion":
            targets.sort(key=lambda human: human.support == "floor")
        rng.shuffle(targets)
        if kind in {"pose", "partial_occlusion", "fully_occluded", "multi"}:
            for human in targets:
                sensor_z = min(
                    maximum_sensor,
                    max(
                        minimum_sensor,
                        human.centre[2] + float(self.sampling["target_sensor_height_offset_m"]),
                    ),
                )
                for distance in distances:
                    for yaw in azimuths:
                        yield (
                            (
                                human.centre[0] - distance * math.cos(yaw),
                                human.centre[1] - distance * math.sin(yaw),
                                sensor_z,
                                yaw,
                            ),
                            None if kind == "multi" else human.human_id,
                            "deterministic config-driven fallback ring search",
                        )
        if kind == "negative":
            xmin, xmax, ymin, ymax = self.xy_bounds
            xy_step = float(self.sampling["negative_search_xy_step_m"])
            yaw_step = int(self.sampling["negative_search_yaw_step_deg"])
            sensor_z = min(maximum_sensor, max(minimum_sensor, 0.50))
            x = xmin
            while x <= xmax + 1e-9:
                y = ymin
                while y <= ymax + 1e-9:
                    for degrees in range(-180, 180, yaw_step):
                        yield ((x, y, sensor_z, math.radians(degrees)), None, "fallback empty-view grid")
                    y += xy_step
                x += xy_step

    def _goal_accepts(
        self,
        goal: dict[str, Any],
        target: Human | None,
        visibility: list[dict[str, Any]],
    ) -> tuple[bool, str]:
        kind = str(goal["kind"])
        by_id = {row["human_id"]: row for row in visibility}
        visible_like = [
            row
            for row in visibility
            if row["status"] in {"visible", "partially_occluded", "truncated"}
            and int(row.get("clear_sample_rays", 0)) > 0
        ]
        if kind == "pose":
            if target is None or target.pose_type != goal["pose_type"]:
                return False, "target pose type mismatch"
            hint = by_id.get(target.human_id)
            if not hint or hint["status"] in {"out_of_fov", "fully_occluded"}:
                return False, "pose target is not geometrically visible"
            return True, "target pose has at least one clear in-frustum sample ray"
        if kind == "multi":
            required = int(goal.get("minimum_visible_humans", 2))
            return (
                len(visible_like) >= required,
                f"geometry-visible count {len(visible_like)}; required {required}",
            )
        if kind == "partial_occlusion":
            hint = by_id.get(target.human_id) if target else None
            return (
                bool(hint and hint.get("occlusion_status_before_truncation") == "partially_occluded"),
                "target has mixed clear and blocked AABB sample rays",
            )
        if kind == "fully_occluded":
            hint = by_id.get(target.human_id) if target else None
            blockers = set(hint.get("first_blockers", [])) if hint else set()
            structural_names = {
                obstacle.name for obstacle in self.obstacles if obstacle.kind == "structure"
            }
            all_samples_in_frustum = bool(hint and int(hint.get("sample_points_in_fov", 0)) == 9)
            structural_wall_only = bool(
                blockers
                and blockers <= structural_names
                and all(name.startswith("wall_") or name.endswith("_wall") for name in blockers)
            )
            return (
                bool(
                    hint
                    and hint.get("occlusion_status_before_truncation") == "fully_occluded"
                    and all_samples_in_frustum
                    and structural_wall_only
                ),
                "all nine target AABB/centre samples are in-frustum and blocked only by a structural wall",
            )
        if kind == "negative":
            return (
                len(visibility) == 0,
                f"human AABBs intersecting the camera frustum: {len(visibility)}",
            )
        return False, f"unsupported goal kind {kind}"

    def _evaluate(
        self,
        goal: dict[str, Any],
        sensor_pose: Pose4,
        target_id: str | None,
        rationale: str,
    ) -> tuple[dict[str, Any] | None, str]:
        target = self.human_by_id.get(target_id) if target_id else None
        if target_id and target is None:
            return None, f"target {target_id} is absent"
        body_pose = self._body_pose_from_sensor(sensor_pose)
        collisions = self._collision_names(body_pose)
        if collisions:
            return None, f"body pose collision/policy failure: {collisions}"
        early_rejection = self._early_goal_rejection(goal, target, sensor_pose)
        if early_rejection is not None:
            return None, early_rejection
        visibility = self._scene_visibility(sensor_pose)
        accepted, acceptance_reason = self._goal_accepts(goal, target, visibility)
        if not accepted:
            return None, acceptance_reason
        reachability = self._reachability(body_pose)
        if bool(self.capture["require_geometry_path"]) and not reachability["reachable"]:
            return None, "no geometry-validated path from any audited spawn"
        if bool(self.capture["require_collision_free_pose"]) and collisions:
            return None, f"collision-free pose required: {collisions}"
        visible_ids = [
            row["human_id"]
            for row in visibility
            if row["status"] in {"visible", "partially_occluded", "truncated"}
            and int(row.get("clear_sample_rays", 0)) > 0
        ]
        fully_occluded_ids = [
            row["human_id"]
            for row in visibility
            if row.get("occlusion_status_before_truncation") == "fully_occluded"
        ]
        target_record = None
        target_hint = None
        if target:
            target_hint = next((row for row in visibility if row["human_id"] == target.human_id), None)
            target_record = {
                "human_id": target.human_id,
                "target_uid": target.target_uid,
                "room": target.room,
                "pose_type": target.pose_type,
                "support": target.support,
                "centre_world_m": list(target.centre),
                "world_aabb_m": [*target.bounds.lower, *target.bounds.upper],
                "geometry_visibility_hint": target_hint,
            }
        special_evidence: dict[str, Any] = {}
        if str(goal["kind"]) == "fully_occluded" and target_hint:
            blockers = list(target_hint.get("first_blockers", []))
            structural_names = {
                obstacle.name for obstacle in self.obstacles if obstacle.kind == "structure"
            }
            special_evidence["fully_occluded_target_evidence"] = {
                "target_id": target.human_id if target else None,
                "aabb_corners_plus_centre_tested": 9,
                "sample_points_in_horizontal_and_vertical_frustum": target_hint.get("sample_points_in_fov"),
                "all_sample_points_in_frustum": target_hint.get("sample_points_in_fov") == 9,
                "clear_sample_rays": target_hint.get("clear_sample_rays"),
                "all_sampled_rays_blocked": target_hint.get("clear_sample_rays") == 0,
                "first_blockers": blockers,
                "all_first_blockers_are_structural_walls": bool(
                    blockers
                    and set(blockers) <= structural_names
                    and all(name.startswith("wall_") or name.endswith("_wall") for name in blockers)
                ),
                "authoritative_render_check_still_required": True,
            }
        if str(goal["kind"]) == "negative":
            special_evidence["negative_prediction_evidence"] = {
                "human_aabbs_intersecting_frustum": len(visibility),
                "predicted_no_human_frustum_view": len(visibility) == 0,
                "authoritative_instance_mask_check_still_required": True,
            }
        return (
            {
                "goal": dict(goal),
                "selection_rationale": rationale,
                "sensor_pose_world_xyzyaw": list(sensor_pose),
                "sensor_pose_world_xyzrpy": [
                    sensor_pose[0], sensor_pose[1], sensor_pose[2], 0.0, 0.0, sensor_pose[3]
                ],
                "body_pose_world_xyzyaw": list(body_pose),
                "body_pose_world_xyzrpy": [body_pose[0], body_pose[1], body_pose[2], 0.0, 0.0, body_pose[3]],
                "horizontal_optical_axis_verified": True,
                "body_collision": {
                    "pass": True,
                    "collisions": [],
                    "box_size_m": list(self.body_size),
                    "horizontal_safety_margin_m": float(self.geometry["horizontal_safety_margin_m"]),
                    "vertical_safety_margin_m": float(self.geometry["vertical_safety_margin_m"]),
                    "method": "oriented UAV box versus conservative transformed obstacle AABBs (2D SAT + z interval)",
                },
                "reachability": reachability,
                "target": target_record,
                "geometry_visible_human_ids": visible_ids,
                "geometry_fully_occluded_human_ids": fully_occluded_ids,
                "geometry_visibility_hints": visibility,
                "goal_geometry_acceptance": acceptance_reason,
                "render_validation_required": True,
                **special_evidence,
            },
            "accepted",
        )

    def generate_pilot_plan(self, seed: int | None = None) -> dict[str, Any]:
        pilot = self.config["pilot"]
        goals = pilot.get("goals")
        if not isinstance(goals, list) or len(goals) != int(pilot["count"]):
            raise SamplingError("pilot.goals count does not match pilot.count")
        seed_value = int(seed if seed is not None else pilot["seed"])
        rng = random.Random(seed_value)
        samples: list[dict[str, Any]] = []
        failures: dict[str, list[str]] = {}
        maximum = int(self.capture["maximum_candidate_frames_per_goal"])
        # Keep enough alternatives for authoritative render validation without
        # turning this small pilot plan into a very large route manifest.  The
        # configured maximum remains the hard evaluation/attempt budget.
        retained_candidate_limit = min(8, maximum)
        for index, goal in enumerate(goals, start=1):
            attempts: list[tuple[Pose4, str | None, str]] = []
            anchor = self._anchor_candidate(goal)
            if anchor:
                attempts.append(anchor)
                attempts.extend(self._anchor_variants(goal))
            attempts.extend(self._generic_candidates(goal, rng))
            reasons: list[str] = []
            accepted_candidates: list[tuple[dict[str, Any], int]] = []
            accepted_pose_keys: set[tuple[float, float, float, float]] = set()
            for attempt_index, (sensor_pose, target_id, rationale) in enumerate(attempts[:maximum], start=1):
                candidate, reason = self._evaluate(goal, sensor_pose, target_id, rationale)
                if candidate is not None:
                    pose_key = tuple(round(value, 9) for value in sensor_pose)
                    if pose_key not in accepted_pose_keys:
                        accepted_pose_keys.add(pose_key)
                        accepted_candidates.append((candidate, attempt_index))
                    if len(accepted_candidates) >= retained_candidate_limit:
                        break
                else:
                    reasons.append(f"attempt {attempt_index}: {reason}")
            if not accepted_candidates:
                failures[str(goal["name"])] = reasons
                continue

            selected, selected_attempt = accepted_candidates[0]
            candidate_payloads: list[dict[str, Any]] = []
            for candidate_number, (candidate, attempt_index) in enumerate(accepted_candidates, start=1):
                candidate_id = f"{index:06d}_c{candidate_number:02d}"
                target_hint = (
                    candidate["target"]["geometry_visibility_hint"]
                    if candidate.get("target")
                    else {
                        "geometry_visible_human_ids": candidate["geometry_visible_human_ids"],
                        "geometry_fully_occluded_human_ids": candidate["geometry_fully_occluded_human_ids"],
                    }
                )
                candidate_payloads.append(
                    {
                        "candidate_id": candidate_id,
                        "candidate_attempt": attempt_index,
                        "selection_rationale": candidate["selection_rationale"],
                        "sensor_pose_world_xyzyaw": candidate["sensor_pose_world_xyzyaw"],
                        "sensor_pose_world_xyzrpy": candidate["sensor_pose_world_xyzrpy"],
                        "body_pose_world_xyzyaw": candidate["body_pose_world_xyzyaw"],
                        "body_pose_world_xyzrpy": candidate["body_pose_world_xyzrpy"],
                        "horizontal_optical_axis_verified": candidate["horizontal_optical_axis_verified"],
                        "body_collision": candidate["body_collision"],
                        "reachability": candidate["reachability"],
                        "target": candidate["target"],
                        "geometry_visibility_hint": target_hint,
                        "geometry_visible_human_ids": candidate["geometry_visible_human_ids"],
                        "geometry_fully_occluded_human_ids": candidate["geometry_fully_occluded_human_ids"],
                        "goal_geometry_acceptance": candidate["goal_geometry_acceptance"],
                        "render_validation_required": True,
                        **(
                            {"fully_occluded_target_evidence": candidate["fully_occluded_target_evidence"]}
                            if "fully_occluded_target_evidence" in candidate
                            else {}
                        ),
                        **(
                            {"negative_prediction_evidence": candidate["negative_prediction_evidence"]}
                            if "negative_prediction_evidence" in candidate
                            else {}
                        ),
                    }
                )

            # Capture consumes the uniform candidates list.  The selected
            # first candidate is also copied at the sample top level for
            # readable reports and compatibility with simple callers.
            selected["sample_id"] = f"{index:06d}"
            selected["goal_index"] = index
            selected["candidate_attempt"] = selected_attempt
            selected["selected_candidate_id"] = candidate_payloads[0]["candidate_id"]
            selected["candidate_attempt_budget"] = maximum
            selected["candidate_count"] = len(candidate_payloads)
            selected["candidates"] = candidate_payloads
            samples.append(selected)
        if failures or len(samples) != int(pilot["count"]):
            raise SamplingError(
                "Could not produce every configured pilot goal: "
                + json.dumps(failures, ensure_ascii=False)
            )
        plan_core = {
            "schema_version": 1,
            "seed": seed_value,
            "world_name": self.world.get("name"),
            "source_scene_version": self.config["world"]["source_version"],
            "samples": samples,
        }
        alignment_difference_deg = float(
            self.uav_audit["current_rgbcam_rotation_difference_deg"]
        )
        alignment_note = (
            "The derived horizontal camera matches the current UAV camera mount orientation."
            if alignment_difference_deg <= 1e-6
            else (
                "The derived horizontal camera orientation differs by "
                f"{alignment_difference_deg:.6f} degrees from the current UAV camera."
            )
        )
        return {
            **plan_core,
            "plan_sha256": _hash_json(plan_core),
            "status": "GEOMETRY_SCREENED_RENDER_VALIDATION_REQUIRED",
            "config_path": str(self.config_path),
            "config_sha256": sha256_file(self.config_path),
            "geometry_audit": self.geometry_audit,
            "uav_audit": self.uav_audit,
            "audited_spawns": self.spawns,
            "camera_frame_contract": {
                "gazebo_sensor_axes": {"forward": "+X", "left": "+Y", "up": "+Z"},
                "ros_optical_axes": {"forward": "+Z", "right": "+X", "down": "+Y"},
                "gazebo_vector_to_optical": "(x_opt,y_opt,z_opt)=(-y_gz,-z_gz,+x_gz)",
                "camera_to_optical_static_rpy_rad": [-math.pi / 2, 0.0, -math.pi / 2],
                "camera_to_optical_quaternion_xyzw": [-0.5, 0.5, -0.5, 0.5],
                "K": [
                    [float(self.camera["intrinsics"]["fx"]), 0.0, float(self.camera["intrinsics"]["cx"])],
                    [0.0, float(self.camera["intrinsics"]["fy"]), float(self.camera["intrinsics"]["cy"])],
                    [0.0, 0.0, 1.0],
                ],
                "nominal_not_calibrated": True,
            },
            "assumptions_and_limits": [
                "Pilot anchors are audited for MA_HumanScene_2026-11-13 and are revalidated on every run.",
                "Furniture collision meshes in this package are OBJ; their exact vertex bounds are transformed to conservative world AABBs.",
                "The UAV collision test uses the parsed 0.47 x 0.47 x 0.11 m body box, configured safety margins, and yaw-aware SAT.",
                "A* proves a static-geometry route while holding the goal yaw; it is not evidence that a dynamic flight controller flew the route.",
                "The inherited spawn body z=0.06 m has 5 mm floor clearance and cannot satisfy the new 30 mm vertical safety margin. Only the existing floor contact margin is waived during initial vertical takeoff.",
                "The route uses max_body_z_m as its transit layer and validates takeoff and final vertical shafts.",
                "AABB-corner ray visibility is a planning hint only. Synchronized instance pixels and visible/full box messages decide final labels and occlusion state.",
                alignment_note,
                "No Gazebo flight, physics stability, or controller dynamics are claimed by this module.",
            ],
        }


def generate_pilot_plan(
    config_path: Path | str | None = None,
    world_path: Path | str | None = None,
    seed: int | None = None,
) -> dict[str, Any]:
    """Convenience import API used by the capture orchestrator."""

    return CameraPoseSampler(config_path=config_path, world_path=world_path).generate_pilot_plan(seed=seed)


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=Path(__file__).with_name("config.yaml"))
    parser.add_argument(
        "--world",
        type=Path,
        default=None,
        help="Optional prepared/derived world. Defaults to scene .runtime world, then source world.",
    )
    parser.add_argument("--seed", type=int, default=None)
    parser.add_argument("--output", type=Path, default=None, help="Optional debug JSON path")
    parser.add_argument("--compact", action="store_true", help="Print compact rather than indented JSON")
    args = parser.parse_args(argv)
    try:
        plan = generate_pilot_plan(args.config.resolve(), args.world.resolve() if args.world else None, args.seed)
    except (OSError, ValueError, SamplingError, ET.ParseError) as error:
        print(f"CAMERA POSE SAMPLER FAIL: {error}", file=sys.stderr)
        return 2
    if args.output:
        atomic_write_json(args.output.resolve(), plan)
    print(json.dumps(plan, ensure_ascii=False, indent=None if args.compact else 2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
