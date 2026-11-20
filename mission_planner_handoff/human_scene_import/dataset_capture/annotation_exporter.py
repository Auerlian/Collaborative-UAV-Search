#!/usr/bin/env python3
"""Decode Gazebo label evidence and export conservative YOLO annotations.

The capture controller is expected to provide four messages with the same
Gazebo simulation timestamp:

* an RGB ``gz.msgs.Image``;
* a semantic label-map ``gz.msgs.Image``;
* a ``visible_2d`` ``gz.msgs.AnnotatedAxisAligned2DBox_V``;
* a ``full_2d`` ``gz.msgs.AnnotatedAxisAligned2DBox_V``.

The derived capture world assigns a distinct semantic label in ``1..120`` to
each human.  Gazebo's labels-map image is RGB8 on the version used by this
project; the numeric semantic label is the *third raw byte* of each pixel
(``label_byte_index=2``).  This is deliberately decoded from the raw message,
before any RGB / BGR colour conversion.

The lossless instance mask is the source of every exported visible box.  A
mask box uses half-open pixel edges: ``[min_x, max_x + 1)`` and
``[min_y, max_y + 1)``.  A YOLO box is emitted only when the mask-derived box
also agrees with Gazebo's ``visible_2d`` box under the configured tolerance.
``full_2d`` is used for conservative visibility classification; it is never
used to invent a detection for a target with no visible pixels.

Public integration points
-------------------------

``decode_gazebo_rgb(message)``
    Return an ``H x W x 3`` uint8 RGB array from a Gazebo Image message.

``decode_semantic_label_map(message)``
    Return an ``H x W`` uint8 array using the required third label byte.

``decode_labeled_boxes(message)``
    Convert a Gazebo annotated-box vector to ``label -> PixelBox``.

``build_frame_annotations(...)``
    Cross-check mask / visible / full evidence and return an AnnotationFrame.

``write_yolo_labels_exclusive(...)`` and related writer helpers
    Commit files without replacing an existing destination.  The commit uses
    a same-directory temporary file plus an atomic hard-link creation.

This module does not subscribe to topics or advance simulation time.  Those
responsibilities stay in the capture state machine so it can prove timestamp
alignment before calling this module.
"""

from __future__ import annotations

from dataclasses import asdict, dataclass, field
from io import BytesIO
import json
import math
import os
from pathlib import Path
from typing import Any, Iterable, Mapping, Sequence
import uuid

import numpy as np
from PIL import Image as PillowImage


# Values from gz/msgs/image.proto (gz-msgs10 on Gazebo Harmonic).
GZ_L_INT8 = 1
GZ_RGB_INT8 = 3
GZ_RGBA_INT8 = 4
GZ_BGRA_INT8 = 5
GZ_BGR_INT8 = 8


class AnnotationError(ValueError):
    """Raised when sensor data cannot be interpreted without guessing."""


@dataclass(frozen=True)
class PixelBox:
    """A 2D box with half-open edges in image pixel coordinates."""

    x_min: float
    y_min: float
    x_max: float
    y_max: float

    def __post_init__(self) -> None:
        values = (self.x_min, self.y_min, self.x_max, self.y_max)
        if not all(math.isfinite(float(value)) for value in values):
            raise AnnotationError(f"box has a non-finite coordinate: {values}")
        if self.x_max <= self.x_min or self.y_max <= self.y_min:
            raise AnnotationError(f"box has non-positive extent: {values}")

    @property
    def width(self) -> float:
        return self.x_max - self.x_min

    @property
    def height(self) -> float:
        return self.y_max - self.y_min

    @property
    def area(self) -> float:
        return self.width * self.height

    def intersection(self, other: "PixelBox") -> "PixelBox | None":
        x_min = max(self.x_min, other.x_min)
        y_min = max(self.y_min, other.y_min)
        x_max = min(self.x_max, other.x_max)
        y_max = min(self.y_max, other.y_max)
        if x_max <= x_min or y_max <= y_min:
            return None
        return PixelBox(x_min, y_min, x_max, y_max)

    def iou(self, other: "PixelBox") -> float:
        overlap = self.intersection(other)
        if overlap is None:
            return 0.0
        union = self.area + other.area - overlap.area
        return overlap.area / union if union > 0.0 else 0.0

    def clipped(self, width: int, height: int) -> "PixelBox | None":
        image = PixelBox(0.0, 0.0, float(width), float(height))
        return self.intersection(image)

    def intersects_image(self, width: int, height: int) -> bool:
        return self.clipped(width, height) is not None

    def touches_or_crosses_border(self, width: int, height: int) -> bool:
        return (
            self.x_min <= 0.0
            or self.y_min <= 0.0
            or self.x_max >= float(width)
            or self.y_max >= float(height)
        )

    def edge_deltas(self, other: "PixelBox") -> tuple[float, float, float, float]:
        return (
            abs(self.x_min - other.x_min),
            abs(self.y_min - other.y_min),
            abs(self.x_max - other.x_max),
            abs(self.y_max - other.y_max),
        )

    def to_dict(self) -> dict[str, float]:
        return {
            "x_min": float(self.x_min),
            "y_min": float(self.y_min),
            "x_max_exclusive": float(self.x_max),
            "y_max_exclusive": float(self.y_max),
            "width": float(self.width),
            "height": float(self.height),
        }


@dataclass(frozen=True)
class MaskEvidence:
    """Visible pixels and their exact half-open bounding box for one label."""

    label_id: int
    visible_pixels: int
    box: PixelBox


@dataclass(frozen=True)
class BoxCrossCheck:
    """Result of comparing a mask-derived box with ``visible_2d``."""

    passed: bool
    iou: float
    edge_deltas_px: tuple[float, float, float, float]
    edge_tolerance_px: float
    minimum_iou: float
    reason: str


@dataclass(frozen=True)
class YoloBox:
    """A validated one-class YOLO box in normalized coordinates."""

    class_id: int
    x_center: float
    y_center: float
    width: float
    height: float

    def line(self, precision: int = 8) -> str:
        validate_yolo_values(
            self.class_id,
            self.x_center,
            self.y_center,
            self.width,
            self.height,
        )
        values = (
            f"{self.x_center:.{precision}f}",
            f"{self.y_center:.{precision}f}",
            f"{self.width:.{precision}f}",
            f"{self.height:.{precision}f}",
        )
        return f"{self.class_id} {' '.join(values)}"

    def to_dict(self) -> dict[str, float | int]:
        return asdict(self)


@dataclass(frozen=True)
class AnnotationPolicy:
    """Thresholds used for evidence checks; all values are recorded metadata."""

    visible_box_edge_tolerance_px: float = 2.0
    minimum_mask_visible_iou: float = 0.90
    full_visible_edge_tolerance_px: float = 2.0
    minimum_visible_to_full_box_area_ratio: float = 0.95
    minimum_visible_pixels: int = 1
    minimum_box_width_px: int = 1
    minimum_box_height_px: int = 1

    def __post_init__(self) -> None:
        if self.visible_box_edge_tolerance_px < 0.0:
            raise AnnotationError("visible-box edge tolerance must be non-negative")
        if self.full_visible_edge_tolerance_px < 0.0:
            raise AnnotationError("full-box edge tolerance must be non-negative")
        for name, value in (
            ("minimum_mask_visible_iou", self.minimum_mask_visible_iou),
            (
                "minimum_visible_to_full_box_area_ratio",
                self.minimum_visible_to_full_box_area_ratio,
            ),
        ):
            if not 0.0 <= value <= 1.0:
                raise AnnotationError(f"{name} must be in [0, 1]")
        if self.minimum_visible_pixels < 1:
            raise AnnotationError("minimum_visible_pixels must be positive")
        if self.minimum_box_width_px < 1 or self.minimum_box_height_px < 1:
            raise AnnotationError("minimum box dimensions must be positive")


@dataclass(frozen=True)
class InstanceAnnotation:
    """All available evidence and the conservative decision for one person."""

    label_id: int
    identity: dict[str, Any]
    visibility_state: str
    visible_pixels: int
    mask_box: PixelBox | None
    visible_sensor_box: PixelBox | None
    full_sensor_box: PixelBox | None
    visible_box_cross_check: BoxCrossCheck | None
    truncated: bool | None
    partially_occluded: bool | None
    occlusion_box_ratio: float | None
    yolo_box: YoloBox | None
    exportable: bool
    issues: tuple[str, ...] = field(default_factory=tuple)

    def to_dict(self) -> dict[str, Any]:
        return {
            "label_id": self.label_id,
            "identity": self.identity,
            "visibility_state": self.visibility_state,
            "visible_pixels": self.visible_pixels,
            "mask_box": self.mask_box.to_dict() if self.mask_box else None,
            "visible_sensor_box": (
                self.visible_sensor_box.to_dict() if self.visible_sensor_box else None
            ),
            "full_sensor_box": (
                self.full_sensor_box.to_dict() if self.full_sensor_box else None
            ),
            "visible_box_cross_check": (
                asdict(self.visible_box_cross_check)
                if self.visible_box_cross_check
                else None
            ),
            "truncated": self.truncated,
            "partially_occluded": self.partially_occluded,
            "occlusion_box_ratio": self.occlusion_box_ratio,
            "yolo_box": self.yolo_box.to_dict() if self.yolo_box else None,
            "exportable": self.exportable,
            "issues": list(self.issues),
        }


@dataclass(frozen=True)
class AnnotationFrame:
    """Annotation result for one synchronized sensor frame."""

    width: int
    height: int
    annotations: tuple[InstanceAnnotation, ...]
    policy: AnnotationPolicy
    errors: tuple[str, ...] = field(default_factory=tuple)

    @property
    def valid(self) -> bool:
        return not self.errors

    @property
    def visible_label_ids(self) -> tuple[int, ...]:
        return tuple(
            item.label_id for item in self.annotations if item.visible_pixels > 0
        )

    @property
    def exported_label_ids(self) -> tuple[int, ...]:
        return tuple(
            item.label_id for item in self.annotations if item.yolo_box is not None
        )

    def yolo_lines(self, precision: int = 8) -> tuple[str, ...]:
        return tuple(
            item.yolo_box.line(precision)
            for item in self.annotations
            if item.yolo_box is not None
        )

    def to_dict(self) -> dict[str, Any]:
        return {
            "valid": self.valid,
            "width": self.width,
            "height": self.height,
            "visible_label_ids": list(self.visible_label_ids),
            "exported_label_ids": list(self.exported_label_ids),
            "policy": asdict(self.policy),
            "errors": list(self.errors),
            "annotations": [item.to_dict() for item in self.annotations],
        }


def _image_message_layout(message: Any, channels: int) -> tuple[int, int, int, memoryview]:
    """Validate a Gazebo Image payload and return its row layout."""

    try:
        width = int(message.width)
        height = int(message.height)
        step = int(message.step)
        data = memoryview(message.data)
    except (AttributeError, TypeError, ValueError) as error:
        raise AnnotationError("object is not a usable gz.msgs.Image") from error
    if width <= 0 or height <= 0:
        raise AnnotationError(f"invalid image dimensions: {width}x{height}")
    if step < width * channels:
        raise AnnotationError(
            f"image row step {step} is smaller than {width}x{channels} bytes"
        )
    expected = step * height
    if data.nbytes != expected:
        raise AnnotationError(
            f"image payload has {data.nbytes} bytes; expected step*height={expected}"
        )
    return width, height, step, data


def _raw_u8_rows(message: Any, channels: int) -> np.ndarray:
    width, height, step, data = _image_message_layout(message, channels)
    raw = np.frombuffer(data, dtype=np.uint8).reshape(height, step)
    # Copy detaches the result from the protobuf message's storage.
    return raw[:, : width * channels].reshape(height, width, channels).copy()


def decode_gazebo_rgb(message: Any) -> np.ndarray:
    """Decode an 8-bit Gazebo Image to an ``H x W x 3`` RGB array.

    Row padding is honoured.  Unsupported or ambiguous formats are rejected
    instead of being silently interpreted as RGB.
    """

    try:
        pixel_format = int(message.pixel_format_type)
    except (AttributeError, TypeError, ValueError) as error:
        raise AnnotationError("Gazebo image has no pixel_format_type") from error
    if pixel_format == GZ_RGB_INT8:
        return _raw_u8_rows(message, 3)
    if pixel_format == GZ_BGR_INT8:
        return _raw_u8_rows(message, 3)[:, :, ::-1].copy()
    if pixel_format == GZ_RGBA_INT8:
        return _raw_u8_rows(message, 4)[:, :, :3].copy()
    if pixel_format == GZ_BGRA_INT8:
        return _raw_u8_rows(message, 4)[:, :, [2, 1, 0]].copy()
    raise AnnotationError(
        f"unsupported Gazebo RGB pixel_format_type={pixel_format}; "
        f"expected one of {GZ_RGB_INT8}, {GZ_BGR_INT8}, "
        f"{GZ_RGBA_INT8}, {GZ_BGRA_INT8}"
    )


def decode_semantic_label_map(
    message: Any,
    *,
    label_byte_index: int = 2,
    require_rgb_int8: bool = True,
) -> np.ndarray:
    """Decode Gazebo's semantic labels map to an ``H x W`` uint8 array.

    On this installed Gazebo 8 sensor, the label map is ``RGB_INT8`` and its
    semantic label is raw byte 3 of each pixel.  Python indexes that byte as
    ``2``.  The default deliberately enforces this observed contract.
    """

    try:
        pixel_format = int(message.pixel_format_type)
    except (AttributeError, TypeError, ValueError) as error:
        raise AnnotationError("label image has no pixel_format_type") from error
    if require_rgb_int8 and pixel_format != GZ_RGB_INT8:
        raise AnnotationError(
            f"semantic labels map must be RGB_INT8 ({GZ_RGB_INT8}); "
            f"got pixel_format_type={pixel_format}"
        )
    if pixel_format not in (GZ_RGB_INT8, GZ_BGR_INT8):
        raise AnnotationError(
            f"semantic labels map must have exactly three 8-bit bytes per pixel; "
            f"got pixel_format_type={pixel_format}"
        )
    if not 0 <= label_byte_index < 3:
        raise AnnotationError("label_byte_index must be 0, 1, or 2")
    raw = _raw_u8_rows(message, 3)
    return raw[:, :, label_byte_index].copy()


def _box_from_annotated_item(
    item: Any,
    *,
    maximum_corner_inclusive: bool,
) -> tuple[int, PixelBox]:
    try:
        label_id = int(item.label)
        box = item.box
        maximum_offset = 1.0 if maximum_corner_inclusive else 0.0
        result = PixelBox(
            float(box.min_corner.x),
            float(box.min_corner.y),
            float(box.max_corner.x) + maximum_offset,
            float(box.max_corner.y) + maximum_offset,
        )
    except (AttributeError, TypeError, ValueError) as error:
        raise AnnotationError("invalid Gazebo annotated 2D box") from error
    if not 0 <= label_id <= 255:
        raise AnnotationError(f"Gazebo label is outside uint8 range: {label_id}")
    return label_id, result


def decode_labeled_boxes(
    message_or_items: Any,
    *,
    ignore_background: bool = True,
    maximum_corner_inclusive: bool = True,
) -> dict[int, PixelBox]:
    """Decode a Gazebo ``AnnotatedAxisAligned2DBox_V`` message.

    A duplicate non-background label is rejected.  The derived world assigns
    exactly one unique label to each human, so silently merging duplicates
    would hide a broken identity contract.  Gazebo ``visible_2d`` uses an
    inclusive maximum pixel index, so the default converts that maximum to a
    half-open edge with ``+1``.  Callers decoding the floating-point
    ``full_2d`` projection pass ``maximum_corner_inclusive=False``.
    """

    items: Iterable[Any]
    if hasattr(message_or_items, "annotated_box"):
        items = message_or_items.annotated_box
    else:
        try:
            items = iter(message_or_items)
        except TypeError as error:
            raise AnnotationError(
                "expected AnnotatedAxisAligned2DBox_V or annotated-box iterable"
            ) from error
    decoded: dict[int, PixelBox] = {}
    for item in items:
        label_id, box = _box_from_annotated_item(
            item,
            maximum_corner_inclusive=maximum_corner_inclusive,
        )
        if ignore_background and label_id == 0:
            continue
        if label_id in decoded:
            raise AnnotationError(f"duplicate bounding box for label {label_id}")
        decoded[label_id] = box
    return decoded


def derive_mask_evidence(label_map: np.ndarray) -> dict[int, MaskEvidence]:
    """Return exact visible pixel evidence for every non-background label.

    The maximum occupied pixel is converted to an exclusive edge by adding
    one, which prevents the common one-pixel-short YOLO box error.
    """

    labels = np.asarray(label_map)
    if labels.ndim != 2:
        raise AnnotationError(f"label map must be 2D; got shape {labels.shape}")
    if labels.dtype != np.uint8:
        if not np.issubdtype(labels.dtype, np.integer):
            raise AnnotationError(f"label map must contain integers; got {labels.dtype}")
        if labels.size and (int(labels.min()) < 0 or int(labels.max()) > 255):
            raise AnnotationError("label map values must be in uint8 range")
        labels = labels.astype(np.uint8)
    result: dict[int, MaskEvidence] = {}
    for raw_label in np.unique(labels):
        label_id = int(raw_label)
        if label_id == 0:
            continue
        ys, xs = np.nonzero(labels == label_id)
        if xs.size == 0:
            continue
        box = PixelBox(
            int(xs.min()),
            int(ys.min()),
            int(xs.max()) + 1,
            int(ys.max()) + 1,
        )
        result[label_id] = MaskEvidence(label_id, int(xs.size), box)
    return result


def cross_check_visible_box(
    mask_box: PixelBox,
    visible_sensor_box: PixelBox,
    *,
    edge_tolerance_px: float = 2.0,
    minimum_iou: float = 0.90,
) -> BoxCrossCheck:
    """Require both bounded edge error and sufficient IoU."""

    if edge_tolerance_px < 0.0 or not 0.0 <= minimum_iou <= 1.0:
        raise AnnotationError("invalid visible-box cross-check thresholds")
    deltas = mask_box.edge_deltas(visible_sensor_box)
    iou = mask_box.iou(visible_sensor_box)
    passed = max(deltas) <= edge_tolerance_px and iou >= minimum_iou
    if passed:
        reason = "mask and visible_2d agree"
    elif max(deltas) > edge_tolerance_px and iou < minimum_iou:
        reason = "edge delta and IoU checks failed"
    elif max(deltas) > edge_tolerance_px:
        reason = "edge delta check failed"
    else:
        reason = "IoU check failed"
    return BoxCrossCheck(
        passed=passed,
        iou=iou,
        edge_deltas_px=deltas,
        edge_tolerance_px=edge_tolerance_px,
        minimum_iou=minimum_iou,
        reason=reason,
    )


def pixel_box_to_yolo(box: PixelBox, width: int, height: int) -> YoloBox:
    """Convert an in-image half-open pixel box to one-class YOLO format."""

    if width <= 0 or height <= 0:
        raise AnnotationError("image dimensions must be positive")
    epsilon = 1e-9
    if (
        box.x_min < -epsilon
        or box.y_min < -epsilon
        or box.x_max > width + epsilon
        or box.y_max > height + epsilon
    ):
        raise AnnotationError(f"box is outside {width}x{height}: {box}")
    result = YoloBox(
        class_id=0,
        x_center=(box.x_min + box.x_max) / (2.0 * width),
        y_center=(box.y_min + box.y_max) / (2.0 * height),
        width=box.width / width,
        height=box.height / height,
    )
    validate_yolo_values(
        result.class_id,
        result.x_center,
        result.y_center,
        result.width,
        result.height,
    )
    return result


def validate_yolo_values(
    class_id: int,
    x_center: float,
    y_center: float,
    width: float,
    height: float,
    *,
    tolerance: float = 1e-9,
) -> None:
    """Validate normalized one-class YOLO coordinates and image containment."""

    if int(class_id) != 0:
        raise AnnotationError(f"class_id must be 0 (game_figure); got {class_id}")
    values = (x_center, y_center, width, height)
    if not all(math.isfinite(float(value)) for value in values):
        raise AnnotationError(f"YOLO values must be finite: {values}")
    if not (0.0 < width <= 1.0 and 0.0 < height <= 1.0):
        raise AnnotationError(f"YOLO width and height must be in (0,1]: {values}")
    if not (0.0 <= x_center <= 1.0 and 0.0 <= y_center <= 1.0):
        raise AnnotationError(f"YOLO center must be in [0,1]: {values}")
    if x_center - width / 2.0 < -tolerance:
        raise AnnotationError(f"YOLO box crosses the left image edge: {values}")
    if x_center + width / 2.0 > 1.0 + tolerance:
        raise AnnotationError(f"YOLO box crosses the right image edge: {values}")
    if y_center - height / 2.0 < -tolerance:
        raise AnnotationError(f"YOLO box crosses the top image edge: {values}")
    if y_center + height / 2.0 > 1.0 + tolerance:
        raise AnnotationError(f"YOLO box crosses the bottom image edge: {values}")


def validate_yolo_line(line: str) -> YoloBox:
    """Parse and validate one serialized YOLO line."""

    fields = line.strip().split()
    if len(fields) != 5:
        raise AnnotationError(f"YOLO line must have five fields: {line!r}")
    try:
        class_id = int(fields[0])
        coordinates = [float(value) for value in fields[1:]]
    except ValueError as error:
        raise AnnotationError(f"YOLO line contains a non-numeric field: {line!r}") from error
    validate_yolo_values(class_id, *coordinates)
    return YoloBox(class_id, *coordinates)


def _identity_record(value: Any, label_id: int) -> dict[str, Any]:
    if isinstance(value, str):
        return {"label_id": label_id, "human_id": value}
    if isinstance(value, Mapping):
        record = dict(value)
        record.setdefault("label_id", label_id)
        if "human_id" not in record:
            raise AnnotationError(f"identity for label {label_id} has no human_id")
        return record
    raise AnnotationError(
        f"identity for label {label_id} must be a human_id string or mapping"
    )


def _boxes_approximately_equal(a: PixelBox, b: PixelBox, tolerance: float) -> bool:
    return max(a.edge_deltas(b)) <= tolerance


def _classify_instance(
    *,
    label_id: int,
    identity: dict[str, Any],
    mask: MaskEvidence | None,
    visible_box: PixelBox | None,
    full_box: PixelBox | None,
    width: int,
    height: int,
    policy: AnnotationPolicy,
) -> InstanceAnnotation:
    issues: list[str] = []
    check: BoxCrossCheck | None = None
    yolo: YoloBox | None = None
    truncated: bool | None = None
    partially_occluded: bool | None = None
    occlusion_ratio: float | None = None

    if mask is None:
        if visible_box is not None:
            issues.append("visible_2d box exists but the semantic mask has zero pixels")
            state = "unknown"
        elif full_box is not None:
            state = (
                "fully_occluded"
                if full_box.intersects_image(width, height)
                else "out_of_fov"
            )
            truncated = False
            partially_occluded = False
        else:
            # Absence from all three label products cannot distinguish a target
            # behind a wall from one outside the frustum.
            state = "unknown"
        return InstanceAnnotation(
            label_id=label_id,
            identity=identity,
            visibility_state=state,
            visible_pixels=0,
            mask_box=None,
            visible_sensor_box=visible_box,
            full_sensor_box=full_box,
            visible_box_cross_check=None,
            truncated=truncated,
            partially_occluded=partially_occluded,
            occlusion_box_ratio=None,
            yolo_box=None,
            exportable=False,
            issues=tuple(issues),
        )

    if mask.visible_pixels < policy.minimum_visible_pixels:
        issues.append(
            f"visible pixel count {mask.visible_pixels} is below "
            f"minimum {policy.minimum_visible_pixels}"
        )
    if mask.box.width < policy.minimum_box_width_px:
        issues.append(
            f"mask box width {mask.box.width:g}px is below "
            f"minimum {policy.minimum_box_width_px}px"
        )
    if mask.box.height < policy.minimum_box_height_px:
        issues.append(
            f"mask box height {mask.box.height:g}px is below "
            f"minimum {policy.minimum_box_height_px}px"
        )

    if visible_box is None:
        issues.append("visible mask has no matching visible_2d sensor box")
    else:
        check = cross_check_visible_box(
            mask.box,
            visible_box,
            edge_tolerance_px=policy.visible_box_edge_tolerance_px,
            minimum_iou=policy.minimum_mask_visible_iou,
        )
        if not check.passed:
            issues.append(f"mask / visible_2d cross-check failed: {check.reason}")

    if full_box is not None and not full_box.intersects_image(width, height):
        issues.append("visible mask exists but full_2d box is outside the image")

    truncated = mask.box.touches_or_crosses_border(width, height)
    if visible_box is not None:
        truncated = truncated or visible_box.touches_or_crosses_border(width, height)
    if full_box is not None:
        # Gazebo full_2d reports sub-pixel geometry bounds but clamps them to
        # the inclusive last pixel (W-1 / H-1).  Keep those floats unshifted
        # for occlusion comparison and use the clamped boundary explicitly.
        truncated = truncated or (
            full_box.x_min <= 0.0
            or full_box.y_min <= 0.0
            or full_box.x_max >= float(width - 1)
            or full_box.y_max >= float(height - 1)
        )

    if full_box is None:
        # Visibility is proven, but full versus partial occlusion is not.
        state = "truncated" if truncated else "unknown"
        partially_occluded = None
        issues.append("full_2d evidence is absent; occlusion state is unknown")
    else:
        clipped_full = full_box.clipped(width, height)
        comparison_box = visible_box or mask.box
        if clipped_full is None:
            state = "unknown"
            partially_occluded = None
        else:
            ratio = comparison_box.area / clipped_full.area
            # Bounding-box area is only a proxy.  It is useful when visible_2d
            # shrinks relative to full_2d, but is never called a pixel-perfect
            # occlusion percentage.
            occlusion_ratio = max(0.0, min(1.0, 1.0 - ratio))
            same_edges = _boxes_approximately_equal(
                comparison_box,
                clipped_full,
                policy.full_visible_edge_tolerance_px,
            )
            sufficiently_full = (
                ratio >= policy.minimum_visible_to_full_box_area_ratio
            )
            partially_occluded = not (same_edges and sufficiently_full)
            if truncated:
                state = "truncated"
            elif partially_occluded:
                state = "partially_occluded"
            else:
                state = "visible"

    hard_failures = [
        issue
        for issue in issues
        if not issue.startswith("full_2d evidence is absent")
    ]
    exportable = visible_box is not None and check is not None and check.passed
    exportable = exportable and not hard_failures
    if exportable:
        yolo = pixel_box_to_yolo(mask.box, width, height)

    return InstanceAnnotation(
        label_id=label_id,
        identity=identity,
        visibility_state=state,
        visible_pixels=mask.visible_pixels,
        mask_box=mask.box,
        visible_sensor_box=visible_box,
        full_sensor_box=full_box,
        visible_box_cross_check=check,
        truncated=truncated,
        partially_occluded=partially_occluded,
        occlusion_box_ratio=occlusion_ratio,
        yolo_box=yolo,
        exportable=exportable,
        issues=tuple(issues),
    )


def build_frame_annotations(
    label_map: np.ndarray,
    visible_boxes: Mapping[int, PixelBox],
    full_boxes: Mapping[int, PixelBox],
    id_map: Mapping[int, Any],
    *,
    policy: AnnotationPolicy | None = None,
) -> AnnotationFrame:
    """Build conservative per-person annotations for one synchronized frame.

    ``id_map`` values may be human-id strings or mappings containing at least
    ``human_id`` (and usually ``target_uid``).  Unknown nonzero sensor labels,
    missing / mismatched ``visible_2d`` evidence, and contradictory evidence
    make the frame invalid.  A valid negative frame has no nonzero mask pixels
    and no ``visible_2d`` boxes; individual absent persons remain ``unknown``
    unless ``full_2d`` proves in-frustum full occlusion or out-of-FOV status.
    """

    chosen_policy = policy or AnnotationPolicy()
    labels = np.asarray(label_map)
    if labels.ndim != 2 or labels.shape[0] <= 0 or labels.shape[1] <= 0:
        raise AnnotationError(f"label map must be a non-empty 2D array: {labels.shape}")
    height, width = (int(labels.shape[0]), int(labels.shape[1]))
    masks = derive_mask_evidence(labels)

    identities: dict[int, dict[str, Any]] = {}
    for raw_label, value in id_map.items():
        label_id = int(raw_label)
        if not 1 <= label_id <= 255:
            raise AnnotationError(f"id_map label must be in 1..255: {label_id}")
        if label_id in identities:
            raise AnnotationError(f"duplicate id_map label: {label_id}")
        identities[label_id] = _identity_record(value, label_id)
    if not identities:
        raise AnnotationError("id_map is empty")

    errors: list[str] = []
    for source_name, labels_seen in (
        ("semantic mask", set(masks)),
        ("visible_2d", {int(value) for value in visible_boxes}),
        ("full_2d", {int(value) for value in full_boxes}),
    ):
        unknown = sorted(labels_seen - set(identities) - {0})
        if unknown:
            errors.append(f"{source_name} contains unknown labels: {unknown}")

    annotations = tuple(
        _classify_instance(
            label_id=label_id,
            identity=identities[label_id],
            mask=masks.get(label_id),
            visible_box=visible_boxes.get(label_id),
            full_box=full_boxes.get(label_id),
            width=width,
            height=height,
            policy=chosen_policy,
        )
        for label_id in sorted(identities)
    )
    for item in annotations:
        if item.visible_pixels > 0 and not item.exportable:
            errors.append(
                f"label {item.label_id} has visible pixels but no verified YOLO box: "
                + "; ".join(item.issues)
            )
        if item.visible_pixels == 0 and item.visible_sensor_box is not None:
            errors.append(
                f"label {item.label_id} has visible_2d evidence but zero mask pixels"
            )

    frame = AnnotationFrame(
        width=width,
        height=height,
        annotations=annotations,
        policy=chosen_policy,
        errors=tuple(errors),
    )
    # Round-trip every line through the strict validator before returning.
    for line in frame.yolo_lines():
        validate_yolo_line(line)
    return frame


def _fsync_directory(path: Path) -> None:
    """Best-effort directory fsync after an atomic link / rename."""

    flags = os.O_RDONLY | getattr(os, "O_DIRECTORY", 0)
    descriptor = os.open(path, flags)
    try:
        os.fsync(descriptor)
    finally:
        os.close(descriptor)


def write_bytes_exclusive_atomic(
    path: str | os.PathLike[str],
    payload: bytes,
    *,
    mode: int = 0o644,
) -> Path:
    """Atomically create ``path`` and refuse to replace an existing file.

    Data is fully written and fsynced to an exclusive same-directory temporary
    file.  ``os.link`` then creates the destination atomically and fails with
    ``FileExistsError`` if another run already owns that name.
    """

    destination = Path(path)
    destination.parent.mkdir(parents=True, exist_ok=True)
    temporary = destination.with_name(
        f".{destination.name}.{os.getpid()}.{uuid.uuid4().hex}.tmp"
    )
    descriptor: int | None = None
    try:
        descriptor = os.open(
            temporary,
            os.O_WRONLY | os.O_CREAT | os.O_EXCL,
            mode,
        )
        with os.fdopen(descriptor, "wb", closefd=True) as stream:
            descriptor = None
            stream.write(payload)
            stream.flush()
            os.fsync(stream.fileno())
        # Hard-link creation has no replacement semantics and is atomic on the
        # local filesystem used by this project.
        os.link(temporary, destination)
        _fsync_directory(destination.parent)
        temporary.unlink()
        _fsync_directory(destination.parent)
        return destination
    except BaseException:
        if descriptor is not None:
            os.close(descriptor)
        temporary.unlink(missing_ok=True)
        raise


def write_text_exclusive_atomic(
    path: str | os.PathLike[str],
    text: str,
    *,
    encoding: str = "utf-8",
) -> Path:
    return write_bytes_exclusive_atomic(path, text.encode(encoding))


def write_json_exclusive_atomic(
    path: str | os.PathLike[str],
    value: Any,
) -> Path:
    payload = json.dumps(
        value,
        ensure_ascii=False,
        indent=2,
        sort_keys=True,
    ) + "\n"
    return write_text_exclusive_atomic(path, payload)


def write_yolo_labels_exclusive(
    path: str | os.PathLike[str],
    frame: AnnotationFrame,
    *,
    precision: int = 8,
    require_valid_frame: bool = True,
) -> Path:
    """Write a YOLO label file, including a valid empty negative file."""

    if require_valid_frame and not frame.valid:
        raise AnnotationError(
            "refusing to export invalid frame: " + "; ".join(frame.errors)
        )
    lines = frame.yolo_lines(precision)
    for line in lines:
        validate_yolo_line(line)
    text = "" if not lines else "\n".join(lines) + "\n"
    return write_text_exclusive_atomic(path, text)


def encode_label_map_png(label_map: np.ndarray) -> bytes:
    """Encode an uint8 identity map as a lossless single-channel PNG."""

    labels = np.asarray(label_map)
    if labels.ndim != 2:
        raise AnnotationError(f"label map must be 2D; got {labels.shape}")
    if labels.dtype != np.uint8:
        if not np.issubdtype(labels.dtype, np.integer):
            raise AnnotationError("label map PNG requires integer values")
        if labels.size and (int(labels.min()) < 0 or int(labels.max()) > 255):
            raise AnnotationError("label map PNG values must be in 0..255")
        labels = labels.astype(np.uint8)
    stream = BytesIO()
    PillowImage.fromarray(labels, mode="L").save(stream, format="PNG")
    return stream.getvalue()


def write_label_map_png_exclusive(
    path: str | os.PathLike[str],
    label_map: np.ndarray,
) -> Path:
    return write_bytes_exclusive_atomic(path, encode_label_map_png(label_map))


__all__ = [
    "AnnotationError",
    "AnnotationFrame",
    "AnnotationPolicy",
    "BoxCrossCheck",
    "InstanceAnnotation",
    "MaskEvidence",
    "PixelBox",
    "YoloBox",
    "build_frame_annotations",
    "cross_check_visible_box",
    "decode_gazebo_rgb",
    "decode_labeled_boxes",
    "decode_semantic_label_map",
    "derive_mask_evidence",
    "encode_label_map_png",
    "pixel_box_to_yolo",
    "validate_yolo_line",
    "validate_yolo_values",
    "write_bytes_exclusive_atomic",
    "write_json_exclusive_atomic",
    "write_label_map_png_exclusive",
    "write_text_exclusive_atomic",
    "write_yolo_labels_exclusive",
]
