#!/usr/bin/env python3
"""Run the full 3-drone Speed Test 2 mission (seed=602) with multi-camera recording and full mission report.

Records synchronized simulation-time videos from:
  - 3 onboard drone FPV cameras (/drone_1/image, /drone_2/image, /drone_3/image)
  - 2 opposite wide-angle corner cameras inside Large Room R2 (56 m^2)
  - Dedicated perspective cameras in Shared Corridors R3 & R8 and every individual room (R0..R10)
  - High-resolution top-down bird's-eye overview camera (seeing straight through the one-sided ceiling)
  - Post-processed Smart Director cut (shared room/corridor focus), Per-Drone Smart Room-Follow feeds,
    annotated bird's-eye overview, and zoomed-in overhead ("upward/top-down") videos of every room (R0..R10).

Also computes and publishes a comprehensive mission report (report.json, report.md, report.html) covering:
  - Flight times, tasks/waypoints/yaw-scans carried, rooms covered
  - Door crossings, doorway mutex waits, and max simultaneous drones per doorway verification
  - 1-drone, 2-drone, and 3-drone co-occupancy durations & events per room and corridor
  - Inter-drone near-hits ("almost hit drones") and obstacle near-hits (walls/furniture/lamps)
  - Trajectory distances, speeds, SLAM vs ground-truth RMSE, attitude/altitude envelopes, and SVG map

Usage (inside WSL Ubuntu with ROS 2 Jazzy & ros2_ws sourced):
    source /opt/ros/jazzy/setup.bash
    source ros2_ws/install/setup.bash
    python3 record_flight_visualization.py
    python3 record_flight_visualization.py --serve       # auto-launch local 4-up web dashboard when done
"""
import argparse
from collections import defaultdict
from datetime import datetime
import json
import math
import os
from pathlib import Path
import shutil
import socket
import subprocess
import sys
import tempfile
import threading
import time
import xml.etree.ElementTree as ET
import zlib

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parent
ROS2_WS = ROOT / "ros2_ws"
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

import generate_map as gm
import generate_world as gw

# Speed Test 2 Trial #23 zero-crash winning parameters (seed=602, penalty=824.62)
BEST_TEST2_PARAMS = {
    "v_max": 1.8082,
    "kr": 1.4270,
    "kd": 1.1784,
    "kdelta": 4.4456,
    "kndrone": 0.1140,
    "kddrone": 1.5262,
}

WORLD_SEED = 602
DRONE_ROTOR_DIAMETER = 0.66  # ~0.66 m tip-to-tip span at DRONE_SCALE=0.6 (radius ~0.33 m)

# Quality presets: (interior_w, interior_h, topdown_w, topdown_h, crop_w, crop_h, director_w, director_h, crf)
QUALITY_PRESETS = {
    "low":    (480,  270,  960,  720, 480, 360,  960, 540, 22),
    "medium": (640,  360, 1280,  960, 640, 480, 1024, 576, 19),
    "high":   (960,  540, 1600, 1200, 720, 540, 1280, 720, 17),
    "ultra":  (1280, 720, 1920, 1440, 960, 720, 1280, 720, 15),
}

# Top-down bird's-eye camera geometry (4:3 aspect ratio; sees straight through Gazebo's one-sided ceiling plane)
TOPDOWN_W = 1600
TOPDOWN_H = 1200
TOPDOWN_Z = 21.0
TOPDOWN_REF_Z = 1.0
TOPDOWN_HALF_X = 10.6
TOPDOWN_HALF_Y = TOPDOWN_HALF_X * (3.0 / 4.0)  # 7.95 m (matches any 4:3 resolution)
TOPDOWN_HFOV = 2.0 * math.atan(TOPDOWN_HALF_X / (TOPDOWN_Z - TOPDOWN_REF_Z))

DRONE_BGR = {
    1: (255, 220, 60),   # Cyan-ish (BGR)
    2: (60, 195, 255),   # Amber (BGR)
    3: (240, 110, 255),  # Magenta (BGR)
}
DRONE_HEX = {
    1: "#38bdf8",
    2: "#fbbf24",
    3: "#e879f9",
}


def _aim_pose(cx: float, cy: float, cz: float, tx: float, ty: float, tz: float) -> str:
    dx, dy, dz = tx - cx, ty - cy, tz - cz
    yaw = math.atan2(dy, dx)
    pitch = math.atan2(-dz, math.hypot(dx, dy))  # Gazebo positive pitch tilts camera downward
    return f"{cx:.3f} {cy:.3f} {cz:.3f} 0.0000 {pitch:.4f} {yaw:.4f}"


def build_camera_specs(
    rooms, types, interior_w: int, interior_h: int, fps: int,
    topdown_w: int = TOPDOWN_W, topdown_h: int = TOPDOWN_H,
) -> list[dict]:
    """Define static Gazebo cameras for seed=602: 1 top-down overview + 2 angles in R2 + corridors + all rooms."""
    specs = [
        {
            "id": "overview_topdown",
            "title": "Bird's-Eye Top-Down Overview (All Rooms)",
            "category": "overhead",
            "room": None,
            "topic": "/viz/overview_topdown/image",
            "pose": f"0.000 0.000 {TOPDOWN_Z:.3f} 0.0000 1.5708 1.5708",
            "width": topdown_w,
            "height": topdown_h,
            "fov": TOPDOWN_HFOV,
            "rate": fps,
        },
        # Large Living Room R2 (x=[-10,-3], y=[-0.5,7.5], 56 m^2): 2 opposite corner angles
        {
            "id": "room_R2_angle1",
            "title": "Large Room R2 (Living Room) — Angle 1 (NW Corner)",
            "category": "large_corridor",
            "room": 2,
            "topic": "/viz/cam_r2_a1/image",
            "pose": _aim_pose(-9.65, 7.15, 2.28, -5.60, 2.20, 1.15),
            "width": interior_w,
            "height": interior_h,
            "fov": 1.65,
            "rate": fps,
        },
        {
            "id": "room_R2_angle2",
            "title": "Large Room R2 (Living Room) — Angle 2 (SE Corner + Door d2)",
            "category": "large_corridor",
            "room": 2,
            "topic": "/viz/cam_r2_a2/image",
            "pose": _aim_pose(-3.30, -0.20, 2.28, -7.00, 4.40, 1.15),
            "width": interior_w,
            "height": interior_h,
            "fov": 1.65,
            "rate": fps,
        },
        # Shared Corridor R3 (x=[-3,-1], y=[-7.5,7.5], 15 m long)
        {
            "id": "room_R3_corridor",
            "title": "Shared Corridor R3 (15m West-Central Spine)",
            "category": "large_corridor",
            "room": 3,
            "topic": "/viz/cam_r3/image",
            "pose": _aim_pose(-2.00, 7.20, 2.25, -2.00, -1.50, 1.10),
            "width": interior_w,
            "height": interior_h,
            "fov": 1.55,
            "rate": fps,
        },
        # Shared Corridor R8 (x=[3.5,5.5], y=[-2.5,7.5], 10 m long)
        {
            "id": "room_R8_corridor",
            "title": "Shared Corridor R8 (10m East Spine)",
            "category": "large_corridor",
            "room": 8,
            "topic": "/viz/cam_r8/image",
            "pose": _aim_pose(4.50, 7.20, 2.25, 4.50, 0.50, 1.15),
            "width": interior_w,
            "height": interior_h,
            "fov": 1.55,
            "rate": fps,
        },
    ]

    # Individual perspective corner camera in each remaining room (R0, R1, R4, R5, R6, R7, R9, R10)
    per_room_corners = {
        0:  (-9.65, -7.15, -5.20, -5.20, "Room R0 (SW Bedroom)"),
        1:  (-9.65, -0.80, -4.80, -2.00, "Room R1 (West Bathroom)"),
        4:  ( 4.65, -7.15,  1.20, -4.60, "Room R4 (S-Center Bedroom)"),
        5:  ( 9.65, -2.85,  6.80, -5.80, "Room R5 (SE Dining Room)"),
        6:  (-0.65, -2.15,  2.00,  0.40, "Room R6 (Center Bedroom)"),
        7:  (-0.65,  7.15,  2.10,  4.10, "Room R7 (Hub Kitchen)"),
        9:  ( 9.65, -2.15,  7.00,  0.80, "Room R9 (East Bedroom)"),
        10: ( 9.65,  7.15,  7.10,  5.00, "Room R10 (NE Bathroom)"),
    }
    for ri, (cx, cy, tx, ty, label) in per_room_corners.items():
        specs.append({
            "id": f"room_R{ri}_{types[ri]}",
            "title": f"{label} — Perspective",
            "category": "room_perspective",
            "room": ri,
            "topic": f"/viz/cam_r{ri}/image",
            "pose": _aim_pose(cx, cy, 2.28, tx, ty, 1.15),
            "width": interior_w,
            "height": interior_h,
            "fov": 1.65,
            "rate": fps,
        })
    return specs


def inject_viz_cameras(base_sdf: Path, out_sdf: Path, cam_specs: list[dict], disable_shadows: bool = True):
    """Copy world.sdf and inject lightweight on-demand (always_on=0) collision-free static Gazebo cameras."""
    tree = ET.parse(base_sdf)
    world = tree.getroot().find("world")
    if disable_shadows:
        scene = world.find("scene")
        if scene is None:
            scene = gw.sub(world, "scene")
        sh = scene.find("shadows")
        if sh is None:
            gw.sub(scene, "shadows", "false")
        else:
            sh.text = "false"
        for light in world.findall("light"):
            cs = light.find("cast_shadows")
            if cs is None:
                gw.sub(light, "cast_shadows", "false")
            else:
                cs.text = "false"
    for spec in cam_specs:
        model = gw.sub(world, "model", name=f"viz_cam_{spec['id']}")
        gw.sub(model, "static", "true")
        gw.sub(model, "pose", spec["pose"])
        link = gw.sub(model, "link", name="link")
        sensor = gw.sub(link, "sensor", name="camera", type="camera")
        gw.sub(sensor, "topic", spec["topic"])
        gw.sub(sensor, "update_rate", str(spec["rate"]))
        # On-demand: Gazebo skips rendering whenever no lazy bridge subscriber is attached!
        gw.sub(sensor, "always_on", "0")
        cam = gw.sub(sensor, "camera")
        gw.sub(cam, "horizontal_fov", f"{spec['fov']:.5f}")
        img = gw.sub(cam, "image")
        gw.sub(img, "width", str(spec["width"]))
        gw.sub(img, "height", str(spec["height"]))
        clip = gw.sub(cam, "clip")
        gw.sub(clip, "near", "0.05")
        gw.sub(clip, "far", "40.0")
    ET.indent(tree.getroot(), space="  ")
    with open(out_sdf, "w", encoding="utf-8", newline="\n") as f:
        f.write("<?xml version='1.0' encoding='UTF-8'?>\n")
        tree.write(f, encoding="unicode")
        f.write("\n")


def room_of_point(x: float, y: float, rooms) -> int:
    for ri, rm in enumerate(rooms):
        if rm.x <= x <= rm.x + rm.w and rm.y <= y <= rm.y + rm.h:
            return ri
    # Fallback to nearest room center
    return min(
        range(len(rooms)),
        key=lambda i: math.hypot(x - (rooms[i].x + rooms[i].w / 2.0), y - (rooms[i].y + rooms[i].h / 2.0)),
    )


def rooms_near_point(x: float, y: float, rooms, prewake_margin_m: float = 0.9) -> set[int]:
    """Return the room containing (x, y) plus any adjacent room within prewake_margin_m (doorway look-ahead)."""
    hits = {room_of_point(x, y, rooms)}
    for ri, rm in enumerate(rooms):
        if (rm.x - prewake_margin_m) <= x <= (rm.x + rm.w + prewake_margin_m) and (
            rm.y - prewake_margin_m
        ) <= y <= (rm.y + rm.h + prewake_margin_m):
            hits.add(ri)
    return hits


def world_to_topdown_px(x: float, y: float, width: int = TOPDOWN_W, height: int = TOPDOWN_H) -> tuple[int, int]:
    u = int(round((x + TOPDOWN_HALF_X) / (2.0 * TOPDOWN_HALF_X) * width))
    v = int(round((TOPDOWN_HALF_Y - y) / (2.0 * TOPDOWN_HALF_Y) * height))
    return max(0, min(width - 1, u)), max(0, min(height - 1, v))


def ros_image_to_bgr(msg) -> np.ndarray | None:
    if msg is None or msg.height == 0 or msg.width == 0:
        return None
    enc = (msg.encoding or "").lower()
    raw = np.frombuffer(msg.data, dtype=np.uint8)
    if enc in ("rgb8", "bgr8"):
        row_bytes = msg.width * 3
        if raw.size < msg.height * msg.step:
            return None
        arr = raw[: msg.height * msg.step].reshape(msg.height, msg.step)[:, :row_bytes].reshape(msg.height, msg.width, 3)
        return cv2.cvtColor(arr, cv2.COLOR_RGB2BGR) if enc == "rgb8" else arr.copy()
    if enc in ("rgba8", "bgra8"):
        row_bytes = msg.width * 4
        if raw.size < msg.height * msg.step:
            return None
        arr = raw[: msg.height * msg.step].reshape(msg.height, msg.step)[:, :row_bytes].reshape(msg.height, msg.width, 4)
        return cv2.cvtColor(arr, cv2.COLOR_RGBA2BGR) if enc == "rgba8" else cv2.cvtColor(arr, cv2.COLOR_BGRA2BGR)
    if enc == "mono8":
        if raw.size < msg.height * msg.step:
            return None
        arr = raw[: msg.height * msg.step].reshape(msg.height, msg.step)[:, : msg.width]
        return cv2.cvtColor(arr, cv2.COLOR_GRAY2BGR)
    return None


def draw_hud_banner(frame: np.ndarray, title: str, subtitle: str = "", accent=(56, 189, 248)) -> np.ndarray:
    out = frame.copy()
    h, w = out.shape[:2]
    scale = max(0.85, min(1.5, w / 640.0))
    bar_h = int(round((38 if subtitle else 26) * scale))
    overlay = out.copy()
    cv2.rectangle(overlay, (0, 0), (w, bar_h), (14, 18, 28), -1)
    cv2.addWeighted(overlay, 0.72, out, 0.28, 0, out)
    cv2.rectangle(out, (0, 0), (max(4, int(round(5 * scale))), bar_h), accent, -1)
    t_thick = max(1, int(round(1.2 * scale)))
    cv2.putText(out, title, (int(round(12 * scale)), int(round(18 * scale))), cv2.FONT_HERSHEY_SIMPLEX, 0.48 * scale, (245, 248, 255), t_thick, cv2.LINE_AA)
    if subtitle:
        cv2.putText(out, subtitle, (int(round(12 * scale)), int(round(33 * scale))), cv2.FONT_HERSHEY_SIMPLEX, 0.38 * scale, (185, 200, 220), 1, cv2.LINE_AA)
    return out


def transcode_to_browser_video(src_path: Path, dst_mp4: Path, fps: float, crf: int = 17) -> Path:
    """Convert raw OpenCV recording to crisp browser-playable H.264 MP4."""
    ffmpeg = shutil.which("ffmpeg")
    if ffmpeg:
        cmd = [
            ffmpeg, "-y", "-loglevel", "error",
            "-i", str(src_path),
            "-r", f"{fps:.2f}",
            "-c:v", "libx264", "-preset", "medium", "-crf", str(crf),
            "-pix_fmt", "yuv420p", "-movflags", "+faststart",
            str(dst_mp4),
        ]
        res = subprocess.run(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, text=True)
        if res.returncode == 0 and dst_mp4.is_file() and dst_mp4.stat().st_size > 0:
            return dst_mp4
    # Fallback: copy/keep source if ffmpeg unavailable
    shutil.copy2(src_path, dst_mp4)
    return dst_mp4


def open_temp_writer(path: Path, width: int, height: int, fps: float) -> cv2.VideoWriter:
    fourcc = cv2.VideoWriter_fourcc(*"MJPG")
    writer = cv2.VideoWriter(str(path), fourcc, fps, (width, height))
    if not writer.isOpened():
        fourcc = cv2.VideoWriter_fourcc(*"mp4v")
        writer = cv2.VideoWriter(str(path), fourcc, fps, (width, height))
    else:
        # High MJPG quality (95/100) avoids blocky double-compression before final H.264 transcode
        try:
            writer.set(cv2.VIDEOWRITER_PROP_QUALITY, 95)
        except Exception:
            pass
    return writer


def build_derived_videos(
    raw_dir: Path,
    videos_dir: Path,
    cam_specs: list[dict],
    telemetry_rows: list[dict],
    rooms,
    types,
    fps: float,
    interior_w: int,
    interior_h: int,
    crop_w: int = 720,
    crop_h: int = 540,
    director_w: int = 1280,
    director_h: int = 720,
    crf: int = 17,
) -> list[dict]:
    """Generate Smart Director, Per-Drone Room Follow, Annotated Overview, and all 11 Per-Room Overhead videos."""
    videos_dir.mkdir(parents=True, exist_ok=True)
    manifest_entries = []

    # 1. Transcode all directly recorded streams (FPV + raw static room/corridor/overview cameras)
    direct_streams = [
        ("drone1_fpv", "Drone 1 — Onboard FPV Camera", "fpv", None, "Live forward camera view from Drone 1"),
        ("drone2_fpv", "Drone 2 — Onboard FPV Camera", "fpv", None, "Live forward camera view from Drone 2"),
        ("drone3_fpv", "Drone 3 — Onboard FPV Camera", "fpv", None, "Live forward camera view from Drone 3"),
    ]
    for spec in cam_specs:
        cid = spec["id"]
        if cid == "overview_topdown":
            direct_streams.append((cid, "Bird's-Eye Top-Down Overview (Clean)", "overhead", None,
                                   "Straight-down view through one-sided ceiling covering all 11 rooms"))
        else:
            direct_streams.append((cid, spec["title"], spec["category"], spec["room"],
                                   f"Fixed perspective camera ({spec['width']}x{spec['height']})"))

    print("[Post] Transcoding direct camera streams to browser H.264 MP4...", flush=True)
    for sid, title, cat, room_idx, desc in direct_streams:
        raw_avi = raw_dir / f"{sid}.avi"
        if not raw_avi.is_file() or raw_avi.stat().st_size < 1024:
            continue
        out_name = "overview_topdown_raw.mp4" if sid == "overview_topdown" else f"{sid}.mp4"
        out_path = transcode_to_browser_video(raw_avi, videos_dir / out_name, fps, crf=crf)
        manifest_entries.append({
            "id": "overview_topdown_raw" if sid == "overview_topdown" else sid,
            "file": f"videos/{out_path.name}",
            "title": title,
            "category": cat,
            "room": room_idx,
            "description": desc,
        })

    # 2. Generate Annotated Bird's-Eye Overview + All 11 Per-Room Overhead ("Upward") Crops
    ov_raw_avi = raw_dir / "overview_topdown.avi"
    if ov_raw_avi.is_file() and ov_raw_avi.stat().st_size > 1024:
        print("[Post] Generating annotated bird's-eye overview & 11 per-room overhead videos...", flush=True)
        cap = cv2.VideoCapture(str(ov_raw_avi))
        ov_w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)) or TOPDOWN_W
        ov_h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT)) or TOPDOWN_H
        ann_avi = raw_dir / "_overview_annotated.avi"
        ann_writer = open_temp_writer(ann_avi, ov_w, ov_h, fps)

        room_writers = {}
        room_crop_boxes = {}
        for ri, rm in enumerate(rooms):
            pad = 0.35
            u0, v0 = world_to_topdown_px(rm.x - pad, rm.y + rm.h + pad, ov_w, ov_h)
            u1, v1 = world_to_topdown_px(rm.x + rm.w + pad, rm.y - pad, ov_w, ov_h)
            u0, u1 = max(0, min(u0, u1)), min(ov_w, max(u0, u1))
            v0, v1 = max(0, min(v0, v1)), min(ov_h, max(v0, v1))
            room_crop_boxes[ri] = (u0, v0, max(u0 + 20, u1), max(v0 + 20, v1))
            room_writers[ri] = open_temp_writer(raw_dir / f"_room_R{ri}_overhead.avi", crop_w, crop_h, fps)

        trails = {1: [], 2: [], 3: []}
        frame_idx = 0
        while True:
            ok, frame = cap.read()
            if not ok:
                break
            row = telemetry_rows[min(frame_idx, len(telemetry_rows) - 1)] if telemetry_rows else None
            t_sim = row["t_sim"] if row else frame_idx / fps

            # Per-room overhead crops (from clean frame + drone markers)
            annotated = frame.copy()
            # Subtle room labels on overview
            for ri, rm in enumerate(rooms):
                cu, cv_ = world_to_topdown_px(rm.x + rm.w / 2.0, rm.y + rm.h / 2.0, ov_w, ov_h)
                lbl = f"R{ri} {types[ri][:3].upper()}"
                cv2.putText(annotated, lbl, (cu - 28, cv_ + 4), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (25, 25, 25), 2, cv2.LINE_AA)
                cv2.putText(annotated, lbl, (cu - 28, cv_ + 4), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (235, 240, 250), 1, cv2.LINE_AA)

            min_pair_dist = float("inf")
            if row:
                dposes = row.get("drones", {})
                pts_3d = {}
                for d_id in (1, 2, 3):
                    dp = dposes.get(str(d_id))
                    if dp and dp.get("gt"):
                        gx, gy, gz = dp["gt"]
                        pts_3d[d_id] = (gx, gy, gz)
                        px = world_to_topdown_px(gx, gy, ov_w, ov_h)
                        trails[d_id].append(px)
                        if len(trails[d_id]) > 1600:
                            trails[d_id].pop(0)
                for a in (1, 2, 3):
                    for b in (1, 2, 3):
                        if b > a and a in pts_3d and b in pts_3d:
                            min_pair_dist = min(min_pair_dist, math.dist(pts_3d[a], pts_3d[b]))

                # Draw trails & live badges on annotated overview
                for d_id in (1, 2, 3):
                    col = DRONE_BGR[d_id]
                    pts = trails[d_id]
                    if len(pts) >= 2:
                        cv2.polylines(annotated, [np.array(pts, dtype=np.int32)], False, col, 2, cv2.LINE_AA)
                    if pts:
                        cv2.circle(annotated, pts[-1], 8, (15, 18, 25), -1, cv2.LINE_AA)
                        cv2.circle(annotated, pts[-1], 6, col, -1, cv2.LINE_AA)
                        cv2.putText(annotated, str(d_id), (pts[-1][0] - 4, pts[-1][1] + 4),
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.4, (10, 12, 18), 1, cv2.LINE_AA)

            # Crop each room's overhead view cleanly with aspect-preserved letterbox
            crop_bar_h = int(round(26 * max(0.85, min(1.5, crop_w / 640.0))))
            for ri, (u0, v0, u1, v1) in room_crop_boxes.items():
                crop = annotated[v0:v1, u0:u1]
                ch, cw = crop.shape[:2]
                scale = min(crop_w / max(1, cw), (crop_h - crop_bar_h) / max(1, ch))
                nw, nh = max(2, int(round(cw * scale))), max(2, int(round(ch * scale)))
                resized = cv2.resize(crop, (nw, nh), interpolation=cv2.INTER_AREA if scale < 1 else cv2.INTER_CUBIC)
                canvas = np.full((crop_h, crop_w, 3), (15, 19, 28), dtype=np.uint8)
                x_off = (crop_w - nw) // 2
                y_off = crop_bar_h + ((crop_h - crop_bar_h) - nh) // 2
                canvas[y_off:y_off + nh, x_off:x_off + nw] = resized
                d_here = []
                if row:
                    for d_id in (1, 2, 3):
                        dp = row.get("drones", {}).get(str(d_id))
                        if dp and dp.get("room") == ri:
                            d_here.append(f"D{d_id}")
                occ_txt = f"Active: {', '.join(d_here)}" if d_here else "Empty"
                canvas = draw_hud_banner(canvas, f"R{ri} ({types[ri].replace('_', ' ').title()}) Overhead | t={t_sim:5.1f}s | {occ_txt}")
                room_writers[ri].write(canvas)

            dist_txt = f"Min Drone Gap: {min_pair_dist:.2f}m" if math.isfinite(min_pair_dist) else "Min Drone Gap: --"
            ann_banner = draw_hud_banner(
                annotated,
                f"BIRD'S-EYE TOP-DOWN OVERVIEW (seed={WORLD_SEED}) | t={t_sim:5.1f}s | {dist_txt}",
                "D1 Cyan · D2 Amber · D3 Magenta  |  Transparent one-sided ceiling overhead view",
            )
            ann_writer.write(ann_banner)
            frame_idx += 1

        cap.release()
        ann_writer.release()
        for w_obj in room_writers.values():
            w_obj.release()

        out_ann = transcode_to_browser_video(ann_avi, videos_dir / "overview_topdown_annotated.mp4", fps, crf=crf)
        manifest_entries.insert(0, {
            "id": "overview_topdown_annotated",
            "file": f"videos/{out_ann.name}",
            "title": "Bird's-Eye Top-Down Overview (Trails + HUD)",
            "category": "overhead",
            "room": None,
            "description": "Full 20x15m building overhead view with live 3-drone trails and inter-drone distance HUD",
        })
        for ri in range(len(rooms)):
            out_r = transcode_to_browser_video(raw_dir / f"_room_R{ri}_overhead.avi", videos_dir / f"room_R{ri}_overhead.mp4", fps, crf=crf)
            manifest_entries.append({
                "id": f"room_R{ri}_overhead",
                "file": f"videos/{out_r.name}",
                "title": f"Room R{ri} ({types[ri].replace('_', ' ').title()}) — Overhead View",
                "category": "room_overhead",
                "room": ri,
                "description": f"Zoomed top-down overhead view of R{ri} ({rooms[ri].w:.1f}x{rooms[ri].h:.1f}m)",
            })

    # 3. Generate Smart Director Cut (shared room/corridor focus) + Per-Drone Smart Room-Follow Feeds
    print("[Post] Generating Smart Director & Per-Drone Room-Follow videos...", flush=True)
    cam_caps = {}
    room_to_cam_ids = defaultdict(list)
    for spec in cam_specs:
        if spec["room"] is not None:
            p = raw_dir / f"{spec['id']}.avi"
            if p.is_file() and p.stat().st_size > 1024:
                cam_caps[spec["id"]] = cv2.VideoCapture(str(p))
                room_to_cam_ids[spec["room"]].append(spec["id"])
    ov_cap = cv2.VideoCapture(str(raw_dir / "_overview_annotated.avi")) if (raw_dir / "_overview_annotated.avi").is_file() else None

    if cam_caps:
        dir_w, dir_h = director_w, director_h
        director_writer = open_temp_writer(raw_dir / "_director_shared_focus.avi", dir_w, dir_h, fps)
        follow_writers = {
            d_id: open_temp_writer(raw_dir / f"_follow_drone{d_id}.avi", interior_w, interior_h, fps)
            for d_id in (1, 2, 3)
        }

        blank = np.full((dir_h, dir_w, 3), (18, 22, 32), dtype=np.uint8)
        frame_idx = 0
        while True:
            frames = {}
            any_ok = False
            for cid, c in cam_caps.items():
                ok, fr = c.read()
                if ok:
                    frames[cid] = fr
                    any_ok = True
            ov_fr = None
            if ov_cap is not None:
                ok_ov, fr_ov = ov_cap.read()
                if ok_ov:
                    ov_fr = fr_ov
            if not any_ok:
                break

            row = telemetry_rows[min(frame_idx, len(telemetry_rows) - 1)] if telemetry_rows else None
            t_sim = row["t_sim"] if row else frame_idx / fps
            drooms = {}
            dinfo = {}
            if row:
                for d_id in (1, 2, 3):
                    dp = row.get("drones", {}).get(str(d_id))
                    if dp and dp.get("room") is not None:
                        drooms[d_id] = int(dp["room"])
                        dinfo[d_id] = dp

            def pick_room_frame(ri: int, alt_seed: int = 0) -> tuple[np.ndarray, str]:
                cids = room_to_cam_ids.get(ri, [])
                if not cids:
                    return (cv2.resize(ov_fr, (dir_w, dir_h)) if ov_fr is not None else blank.copy()), "Overview"
                # Alternate between Angle 1 & Angle 2 in Large Room R2 every ~8s of sim time
                idx = (int(t_sim // 8.0) + alt_seed) % len(cids)
                cid = cids[idx]
                fr = frames.get(cid, blank)
                if fr.shape[1] != dir_w or fr.shape[0] != dir_h:
                    fr = cv2.resize(fr, (dir_w, dir_h))
                tag = f"R{ri} {types[ri].replace('_', ' ').title()}" + (f" (Angle {idx + 1})" if len(cids) > 1 else "")
                return fr, tag

            # Group occupancy check for Smart Director
            occ = defaultdict(list)
            for d_id, ri in drooms.items():
                occ[ri].append(d_id)
            best_shared = max(occ.items(), key=lambda kv: (len(kv[1]), types[kv[0]] == gw.CORRIDOR)) if occ else (2, [])

            if len(best_shared[1]) >= 2:
                ri_sh, d_list = best_shared
                base_fr, tag = pick_room_frame(ri_sh, alt_seed=0)
                d_str = " + ".join(f"D{d}" for d in sorted(d_list))
                mode_lbl = f"ALL 3 DRONES IN {tag}" if len(d_list) == 3 else f"SHARED SPACE ({d_str}) IN {tag}"
                dir_fr = draw_hud_banner(base_fr, mode_lbl, f"t={t_sim:5.1f}s | Auto-tracking shared room/corridor", (56, 210, 140))
            else:
                # All 3 drones are split in different rooms -> 2x2 quad of [Overview | D1 Room | D2 Room | D3 Room]
                hw, hh = dir_w // 2, dir_h // 2
                quad = np.full((dir_h, dir_w, 3), (14, 18, 26), dtype=np.uint8)
                ov_tile = cv2.resize(ov_fr, (hw, hh)) if ov_fr is not None else cv2.resize(blank, (hw, hh))
                quad[0:hh, 0:hw] = ov_tile
                slots = [(1, hw, 0), (2, 0, hh), (3, hw, hh)]
                for d_id, ox, oy in slots:
                    ri = drooms.get(d_id, 2)
                    fr_d, tag_d = pick_room_frame(ri, alt_seed=d_id)
                    tile = cv2.resize(fr_d, (hw, hh))
                    cv2.rectangle(tile, (0, 0), (hw, 18), (14, 18, 28), -1)
                    cv2.putText(tile, f"D{d_id}: {tag_d}", (6, 13), cv2.FONT_HERSHEY_SIMPLEX, 0.36, DRONE_BGR[d_id], 1, cv2.LINE_AA)
                    quad[oy:oy + hh, ox:ox + hw] = tile
                dir_fr = draw_hud_banner(quad, f"SPLIT COVERAGE (3 Separate Rooms) | t={t_sim:5.1f}s", "", (180, 140, 255))
            director_writer.write(dir_fr)

            # Per-drone continuous room-follow feeds
            for d_id in (1, 2, 3):
                ri = drooms.get(d_id, 2)
                fr_d, tag_d = pick_room_frame(ri, alt_seed=d_id - 1)
                if fr_d.shape[1] != interior_w or fr_d.shape[0] != interior_h:
                    fr_d = cv2.resize(fr_d, (interior_w, interior_h), interpolation=cv2.INTER_AREA)
                dp = dinfo.get(d_id, {})
                spd = dp.get("speed", 0.0)
                gz = dp.get("gt", [0, 0, 0])[2] if dp.get("gt") else 0.0
                peers = [f"D{o}" for o in sorted(occ.get(ri, [])) if o != d_id]
                peer_txt = f" | Shared with {', '.join(peers)}" if peers else " | Solo"
                out_f = draw_hud_banner(
                    fr_d,
                    f"DRONE {d_id} ROOM FOLLOW -> {tag_d}",
                    f"t={t_sim:5.1f}s | v={spd:.2f} m/s | z={gz:.2f}m{peer_txt}",
                    DRONE_BGR[d_id],
                )
                follow_writers[d_id].write(out_f)

            frame_idx += 1

        for c in cam_caps.values():
            c.release()
        if ov_cap is not None:
            ov_cap.release()
        director_writer.release()
        for fw in follow_writers.values():
            fw.release()

        out_dir = transcode_to_browser_video(raw_dir / "_director_shared_focus.avi", videos_dir / "director_shared_focus.mp4", fps, crf=crf)
        manifest_entries.insert(0, {
            "id": "director_shared_focus",
            "file": f"videos/{out_dir.name}",
            "title": "Smart Director Cut (Shared Rooms & Corridors)",
            "category": "director",
            "room": None,
            "description": "Auto-records shared rooms/corridors when 2-3 drones meet (alternating R2 angles) and 4-way view when split",
        })
        for d_id in (1, 2, 3):
            out_f = transcode_to_browser_video(raw_dir / f"_follow_drone{d_id}.avi", videos_dir / f"follow_drone{d_id}.mp4", fps, crf=crf)
            manifest_entries.insert(d_id, {
                "id": f"follow_drone{d_id}",
                "file": f"videos/{out_f.name}",
                "title": f"Drone {d_id} — Smart Room Follow",
                "category": "director",
                "room": None,
                "description": f"Continuously tracks whichever room or corridor Drone {d_id} is currently operating in",
            })

    return manifest_entries


def compute_mission_report(
    telemetry_rows: list[dict],
    door_events: list[dict],
    drone_summaries: list[dict],
    rooms,
    types,
    walls,
    doors,
    furniture,
    wall_elapsed_s: float,
    sim_duration_s: float,
) -> dict:
    """Compute comprehensive multi-drone flight, co-occupancy, doorway, and near-hit analytics."""
    # Precompute SDF obstacle geometry (walls, tall furniture, ceiling lamps)
    wall_boxes_list = []
    for w in walls:
        for (cx, cy, cz), (sx, sy, sz) in gw.wall_boxes(w, doors):
            if cz < gw.DOOR_HEIGHT:
                wall_boxes_list.append(((cx - sx / 2, cy - sy / 2, cx + sx / 2, cy + sy / 2), 0.0, gw.WALL_HEIGHT, w.name))
    furn_boxes = [
        (p.rect, p.z, p.top, f"R{ri}:{p.model.name}")
        for ri, items in enumerate(furniture)
        for p in items
    ]

    # Doorway zones (0.55 m depth x 1.1 m width around each door center)
    door_zone_defs = []
    for di, d in enumerate(doors):
        if d.axis == "x":
            door_zone_defs.append((f"d{di}", (d.coord - 0.55, d.centre - 0.55, d.coord + 0.55, d.centre + 0.55)))
        else:
            door_zone_defs.append((f"d{di}", (d.centre - 0.55, d.coord - 0.55, d.centre + 0.55, d.coord + 0.55)))

    # Time-series accumulators
    per_drone_dist = {1: 0.0, 2: 0.0, 3: 0.0}
    per_drone_prev = {}
    per_drone_speeds = {1: [], 2: [], 3: []}
    per_drone_alts = {1: [], 2: [], 3: []}
    per_drone_max_tilt = {1: 0.0, 2: 0.0, 3: 0.0}
    per_drone_slam_err = {1: [], 2: [], 3: []}
    per_drone_rooms = {1: set(), 2: set(), 3: set()}

    # Co-occupancy (1, 2, 3 drones in same room/corridor)
    occ_time = {"3_same_room": 0.0, "3_same_corridor": 0.0, "2_same_room": 0.0, "2_same_corridor": 0.0, "all_split_1_each": 0.0}
    room_occ_time = {ri: {"1": 0.0, "2": 0.0, "3": 0.0, "visitors": set()} for ri in range(len(rooms))}
    active_group_ep = {}  # key -> {"start": t, "end": t, "room": ri, "drones": tuple}
    group_episodes = []

    # Door concurrency check from ground truth
    max_simultaneous_in_door = {f"d{di}": 0 for di in range(len(doors))}

    # Inter-drone near-hit tracking
    pair_min_3d = {"D1-D2": float("inf"), "D1-D3": float("inf"), "D2-D3": float("inf")}
    pair_min_xy = {"D1-D2": float("inf"), "D1-D3": float("inf"), "D2-D3": float("inf")}
    active_near_drone = {}
    drone_near_events = []

    # Obstacle near-hit tracking (per drone)
    drone_min_obs = {1: (float("inf"), ""), 2: (float("inf"), ""), 3: (float("inf"), "")}
    active_near_obs = {}
    obs_near_events = []

    # Subsampled trajectories for SVG map
    svg_trails = {1: [], 2: [], 3: []}

    prev_t = None
    for idx, row in enumerate(telemetry_rows):
        t = float(row["t_sim"])
        dt = (t - prev_t) if prev_t is not None and 0.0 < (t - prev_t) < 2.0 else 0.0
        prev_t = t

        drones_map = row.get("drones", {})
        gt_pts = {}
        d_rooms_now = {}
        for d_id in (1, 2, 3):
            dp = drones_map.get(str(d_id))
            if not dp or not dp.get("gt"):
                continue
            gx, gy, gz = dp["gt"]
            gt_pts[d_id] = (gx, gy, gz)
            ri = int(dp["room"])
            d_rooms_now[d_id] = ri
            per_drone_rooms[d_id].add(ri)
            if gz > 0.35:
                per_drone_alts[d_id].append(gz)
            if dp.get("speed") is not None:
                per_drone_speeds[d_id].append(float(dp["speed"]))
            tilt = max(abs(float(dp.get("roll_deg", 0.0))), abs(float(dp.get("pitch_deg", 0.0))))
            per_drone_max_tilt[d_id] = max(per_drone_max_tilt[d_id], tilt)
            if d_id in per_drone_prev:
                step_d = math.dist(per_drone_prev[d_id], (gx, gy, gz))
                if step_d < 2.0:
                    per_drone_dist[d_id] += step_d
            per_drone_prev[d_id] = (gx, gy, gz)
            if dp.get("slam"):
                sx, sy, sz = dp["slam"]
                per_drone_slam_err[d_id].append(math.dist((gx, gy, gz), (sx, sy, sz)))
            if idx % 2 == 0:
                svg_trails[d_id].append((round(gx, 2), round(gy, 2)))

            # Check obstacle clearance when airborne (gz >= 0.45 m)
            if gz >= 0.45:
                best_obs_d = float("inf")
                best_obs_name = ""
                for rect, z0, z1, name in wall_boxes_list:
                    dxy = gw.distance_to_rect(gx, gy, rect)
                    if dxy < best_obs_d:
                        best_obs_d, best_obs_name = dxy, name
                for rect, z0, z1, name in furn_boxes:
                    dxy = gw.distance_to_rect(gx, gy, rect)
                    dz_o = max(z0 - gz, 0.0, gz - z1)
                    d3 = math.hypot(dxy, dz_o)
                    if d3 < best_obs_d:
                        best_obs_d, best_obs_name = d3, name
                if best_obs_d < drone_min_obs[d_id][0]:
                    drone_min_obs[d_id] = (best_obs_d, best_obs_name)
                # Track obstacle near-hit episodes (< 0.45 m from surface, ~0.12 m rotor tip clearance)
                if best_obs_d < 0.45:
                    ep = active_near_obs.get(d_id)
                    if ep is None:
                        active_near_obs[d_id] = {
                            "drone": f"drone{d_id}",
                            "t_start": round(t, 2),
                            "t_min": round(t, 2),
                            "min_dist_m": round(best_obs_d, 3),
                            "obstacle": best_obs_name,
                            "room": f"R{ri} ({types[ri]})",
                            "pos": [round(gx, 2), round(gy, 2), round(gz, 2)],
                        }
                    else:
                        if best_obs_d < ep["min_dist_m"]:
                            ep["min_dist_m"] = round(best_obs_d, 3)
                            ep["t_min"] = round(t, 2)
                            ep["obstacle"] = best_obs_name
                            ep["pos"] = [round(gx, 2), round(gy, 2), round(gz, 2)]
                elif d_id in active_near_obs and best_obs_d > 0.55:
                    ep = active_near_obs.pop(d_id)
                    ep["t_end"] = round(t, 2)
                    obs_near_events.append(ep)

        # Doorway simultaneous occupancy verification
        for dname, (x0, y0, x1, y1) in door_zone_defs:
            cnt = sum(1 for gx, gy, gz in gt_pts.values() if gz >= 0.40 and x0 <= gx <= x1 and y0 <= gy <= y1)
            if cnt > max_simultaneous_in_door[dname]:
                max_simultaneous_in_door[dname] = cnt

        # Room & corridor co-occupancy stats
        by_room = defaultdict(list)
        for d_id, ri in d_rooms_now.items():
            by_room[ri].append(d_id)
        for ri, dlist in by_room.items():
            k_str = str(min(3, len(dlist)))
            room_occ_time[ri][k_str] += dt
            room_occ_time[ri]["visitors"].update(dlist)

        max_group = max((len(v) for v in by_room.values()), default=0)
        if max_group == 3:
            ri3 = next(ri for ri, v in by_room.items() if len(v) == 3)
            if types[ri3] == gw.CORRIDOR:
                occ_time["3_same_corridor"] += dt
            else:
                occ_time["3_same_room"] += dt
        elif max_group == 2:
            ri2 = next(ri for ri, v in by_room.items() if len(v) == 2)
            if types[ri2] == gw.CORRIDOR:
                occ_time["2_same_corridor"] += dt
            else:
                occ_time["2_same_room"] += dt
        elif len(d_rooms_now) == 3:
            occ_time["all_split_1_each"] += dt

        # Track distinct multi-drone (2 or 3 drones) co-occupancy episodes
        current_multi_keys = set()
        for ri, dlist in by_room.items():
            if len(dlist) >= 2:
                key = (ri, tuple(sorted(dlist)))
                current_multi_keys.add(key)
                if key not in active_group_ep:
                    active_group_ep[key] = {
                        "room": f"R{ri} ({types[ri]})",
                        "is_corridor": types[ri] == gw.CORRIDOR,
                        "count": len(dlist),
                        "drones": [f"D{d}" for d in sorted(dlist)],
                        "t_start": round(t, 2),
                        "t_end": round(t, 2),
                    }
                else:
                    active_group_ep[key]["t_end"] = round(t, 2)
        for key in list(active_group_ep.keys()):
            if key not in current_multi_keys:
                ep = active_group_ep.pop(key)
                dur = round(ep["t_end"] - ep["t_start"], 2)
                if dur >= 0.5:
                    ep["duration_s"] = dur
                    group_episodes.append(ep)

        # Inter-drone near-hits ("almost hit drones but didn't")
        for a, b in ((1, 2), (1, 3), (2, 3)):
            if a not in gt_pts or b not in gt_pts:
                continue
            pa, pb = gt_pts[a], gt_pts[b]
            if pa[2] < 0.35 or pb[2] < 0.35:
                continue
            d3 = math.dist(pa, pb)
            dxy = math.hypot(pa[0] - pb[0], pa[1] - pb[1])
            pkey = f"D{a}-D{b}"
            pair_min_3d[pkey] = min(pair_min_3d[pkey], d3)
            pair_min_xy[pkey] = min(pair_min_xy[pkey], dxy)

            if d3 < 1.25:
                ep = active_near_drone.get(pkey)
                mid = [(pa[k] + pb[k]) / 2.0 for k in range(3)]
                rm_mid = room_of_point(mid[0], mid[1], rooms)
                if ep is None:
                    active_near_drone[pkey] = {
                        "pair": pkey,
                        "t_start": round(t, 2),
                        "t_min": round(t, 2),
                        "min_dist_3d_m": round(d3, 3),
                        "min_dist_xy_m": round(dxy, 3),
                        "rotor_gap_m": round(max(0.0, d3 - DRONE_ROTOR_DIAMETER), 3),
                        "severity": "critical (<0.85m)" if d3 < 0.85 else "close (<1.25m)",
                        "room": f"R{rm_mid} ({types[rm_mid]})",
                        "pos": [round(mid[0], 2), round(mid[1], 2), round(mid[2], 2)],
                    }
                else:
                    if d3 < ep["min_dist_3d_m"]:
                        ep["min_dist_3d_m"] = round(d3, 3)
                        ep["min_dist_xy_m"] = round(dxy, 3)
                        ep["rotor_gap_m"] = round(max(0.0, d3 - DRONE_ROTOR_DIAMETER), 3)
                        ep["severity"] = "critical (<0.85m)" if d3 < 0.85 else "close (<1.25m)"
                        ep["t_min"] = round(t, 2)
                        ep["room"] = f"R{rm_mid} ({types[rm_mid]})"
                        ep["pos"] = [round(mid[0], 2), round(mid[1], 2), round(mid[2], 2)]
            elif pkey in active_near_drone and d3 > 1.45:
                ep = active_near_drone.pop(pkey)
                ep["t_end"] = round(t, 2)
                drone_near_events.append(ep)

    # Flush open episodes
    for ep in active_group_ep.values():
        dur = round(ep["t_end"] - ep["t_start"], 2)
        if dur >= 0.5:
            ep["duration_s"] = dur
            group_episodes.append(ep)
    for ep in active_near_drone.values():
        ep["t_end"] = round(prev_t or 0.0, 2)
        drone_near_events.append(ep)
    for ep in active_near_obs.values():
        ep["t_end"] = round(prev_t or 0.0, 2)
        obs_near_events.append(ep)

    # Door crossing summary
    per_door_stats = defaultdict(lambda: {"crossings": 0, "waits": 0, "total_wait_s": 0.0, "max_wait_s": 0.0, "drones": []})
    for ev in door_events:
        st = per_door_stats[ev["door"]]
        st["crossings"] += 1
        if ev["wait_s"] >= 0.05:
            st["waits"] += 1
            st["total_wait_s"] = round(st["total_wait_s"] + ev["wait_s"], 2)
            st["max_wait_s"] = max(st["max_wait_s"], round(ev["wait_s"], 2))
        if ev["drone"] not in st["drones"]:
            st["drones"].append(ev["drone"])

    all_rooms_visited = sorted(per_drone_rooms[1] | per_drone_rooms[2] | per_drone_rooms[3])
    total_area = sum(r.w * r.h for r in rooms)
    covered_area = sum(rooms[i].w * rooms[i].h for i in all_rooms_visited)

    # Enrich per-drone summaries
    enriched_drones = []
    for ds in drone_summaries:
        d_id = ds["drone_id"]
        spds = per_drone_speeds[d_id]
        alts = per_drone_alts[d_id]
        errs = per_drone_slam_err[d_id]
        rmse = math.sqrt(sum(e * e for e in errs) / len(errs)) if errs else 0.0
        d_doors = [ev for ev in door_events if ev["drone"] == f"drone{d_id}"]
        enriched_drones.append({
            **ds,
            "distance_m": round(per_drone_dist[d_id], 2),
            "avg_speed_mps": round(sum(spds) / len(spds), 3) if spds else 0.0,
            "peak_speed_mps": round(max(spds), 3) if spds else 0.0,
            "min_alt_m": round(min(alts), 2) if alts else 0.0,
            "max_alt_m": round(max(alts), 2) if alts else 0.0,
            "max_tilt_deg": round(per_drone_max_tilt[d_id], 1),
            "slam_ate_rmse_m": round(rmse, 3),
            "slam_max_err_m": round(max(errs), 3) if errs else 0.0,
            "rooms_visited": [f"R{r} ({types[r]})" for r in sorted(per_drone_rooms[d_id])],
            "doors_crossed": len(d_doors),
            "door_waits": sum(1 for ev in d_doors if ev["wait_s"] >= 0.05),
            "door_wait_total_s": round(sum(ev["wait_s"] for ev in d_doors), 2),
            "min_obstacle_dist_m": round(drone_min_obs[d_id][0], 3) if math.isfinite(drone_min_obs[d_id][0]) else None,
            "closest_obstacle": drone_min_obs[d_id][1],
        })

    # Per-room occupancy table
    room_table = []
    for ri, rm in enumerate(rooms):
        ro = room_occ_time[ri]
        room_table.append({
            "room_id": f"R{ri}",
            "type": types[ri],
            "size_m": f"{rm.w:.1f}x{rm.h:.1f}",
            "area_m2": round(rm.w * rm.h, 1),
            "visitors": [f"D{d}" for d in sorted(ro["visitors"])],
            "solo_1d_s": round(ro["1"], 1),
            "shared_2d_s": round(ro["2"], 1),
            "shared_3d_s": round(ro["3"], 1),
        })

    report = {
        "generated_at": datetime.now().isoformat(timespec="seconds"),
        "world_seed": WORLD_SEED,
        "params": BEST_TEST2_PARAMS,
        "flight_time": {
            "sim_duration_s": round(sim_duration_s, 2),
            "wall_duration_s": round(wall_elapsed_s, 2),
            "avg_rtf": round(sim_duration_s / max(1e-3, wall_elapsed_s), 3),
            "fleet_total_flight_time_s": round(sum(d["elapsed_s"] for d in enriched_drones), 2),
        },
        "tasks": {
            "total_waypoints_completed": sum(d["wps_completed"] for d in enriched_drones),
            "total_waypoints_planned": sum(d["wps_total"] for d in enriched_drones),
            "inspection_goals_with_yaw": sum(d.get("yaw_goals_completed", 0) for d in enriched_drones),
            "rooms_covered": len(all_rooms_visited),
            "rooms_total": len(rooms),
            "area_covered_pct": round(100.0 * covered_area / max(1e-3, total_area), 1),
            "all_drones_succeeded": all(d["status"] == "success" for d in enriched_drones),
            "total_stage_penalty": round(sum(d["total_penalty"] for d in enriched_drones), 3),
        },
        "doors": {
            "total_crossings": len(door_events),
            "unique_doors_used": len(per_door_stats),
            "total_mutex_waits": sum(1 for ev in door_events if ev["wait_s"] >= 0.05),
            "total_wait_time_s": round(sum(ev["wait_s"] for ev in door_events), 2),
            "max_simultaneous_in_any_door": max(max_simultaneous_in_door.values(), default=0),
            "single_drone_door_rule_passed": max(max_simultaneous_in_door.values(), default=0) <= 1,
            "per_door": {k: dict(v, max_simultaneous=max_simultaneous_in_door.get(k, 0)) for k, v in sorted(per_door_stats.items())},
            "events": door_events,
        },
        "multi_drone_interactions": {
            "durations_s": {k: round(v, 2) for k, v in occ_time.items()},
            "episode_counts": {
                "3_drones_same_room": sum(1 for e in group_episodes if e["count"] == 3 and not e["is_corridor"]),
                "3_drones_same_corridor": sum(1 for e in group_episodes if e["count"] == 3 and e["is_corridor"]),
                "2_drones_same_room": sum(1 for e in group_episodes if e["count"] == 2 and not e["is_corridor"]),
                "2_drones_same_corridor": sum(1 for e in group_episodes if e["count"] == 2 and e["is_corridor"]),
            },
            "episodes": sorted(group_episodes, key=lambda e: e["t_start"]),
            "per_room_table": room_table,
        },
        "near_hits": {
            "inter_drone_min_3d_m": {k: (round(v, 3) if math.isfinite(v) else None) for k, v in pair_min_3d.items()},
            "inter_drone_min_xy_m": {k: (round(v, 3) if math.isfinite(v) else None) for k, v in pair_min_xy.items()},
            "inter_drone_overall_min_m": round(min(pair_min_3d.values()), 3) if any(math.isfinite(v) for v in pair_min_3d.values()) else None,
            "inter_drone_close_count": len(drone_near_events),
            "inter_drone_critical_count": sum(1 for e in drone_near_events if e["min_dist_3d_m"] < 0.85),
            "inter_drone_events": sorted(drone_near_events, key=lambda e: e["min_dist_3d_m"]),
            "obstacle_near_hit_count": len(obs_near_events),
            "obstacle_events": sorted(obs_near_events, key=lambda e: e["min_dist_m"])[:25],
        },
        "drones": enriched_drones,
        "svg_data": {
            "trails": {str(k): v for k, v in svg_trails.items()},
            "near_hit_pts": [
                {"pair": e["pair"], "x": e["pos"][0], "y": e["pos"][1], "dist": e["min_dist_3d_m"]}
                for e in drone_near_events
            ],
        },
    }
    return report


def render_svg_map(rooms, types, walls, doors, furniture, report: dict) -> str:
    """Build a crisp inline SVG floorplan showing walls, doors, lamps, 3-drone paths, and near-hit markers."""
    W, H = 760, 570
    xmin, xmax = -10.3, 10.3
    ymin, ymax = -7.8, 7.8

    def sx(x):
        return (x - xmin) / (xmax - xmin) * W

    def sy(y):
        return (ymax - y) / (ymax - ymin) * H

    parts = [
        f'<svg viewBox="0 0 {W} {H}" xmlns="http://www.w3.org/2000/svg" '
        'style="width:100%;max-width:820px;background:#0b1120;border-radius:10px;border:1px solid #1e293b;">'
    ]
    # Room fills & labels
    for ri, rm in enumerate(rooms):
        fill = "#162033" if types[ri] == gw.CORRIDOR else "#111827"
        parts.append(
            f'<rect x="{sx(rm.x):.1f}" y="{sy(rm.y + rm.h):.1f}" '
            f'width="{sx(rm.x + rm.w) - sx(rm.x):.1f}" height="{sy(rm.y) - sy(rm.y + rm.h):.1f}" '
            f'fill="{fill}" stroke="#1e293b" stroke-width="1"/>'
        )
        parts.append(
            f'<text x="{sx(rm.x + rm.w / 2):.1f}" y="{sy(rm.y + rm.h / 2):.1f}" '
            f'fill="#64748b" font-size="11" font-family="monospace" text-anchor="middle">'
            f'R{ri} ({types[ri][:3]})</text>'
        )
    # Ceiling lamps
    for items in furniture:
        for p in items:
            if p.z >= 1.50:
                cx = (p.rect[0] + p.rect[2]) / 2.0
                cy = (p.rect[1] + p.rect[3]) / 2.0
                parts.append(f'<circle cx="{sx(cx):.1f}" cy="{sy(cy):.1f}" r="5" fill="#f59e0b" fill-opacity="0.35" stroke="#f59e0b" stroke-width="1"/>')
    # Solid walls
    for w in walls:
        for (cx, cy, cz), (bw, bd, _) in gw.wall_boxes(w, doors):
            if cz < gw.DOOR_HEIGHT:
                parts.append(
                    f'<rect x="{sx(cx - bw / 2):.1f}" y="{sy(cy + bd / 2):.1f}" '
                    f'width="{max(2.0, sx(cx + bw / 2) - sx(cx - bw / 2)):.1f}" '
                    f'height="{max(2.0, sy(cy - bd / 2) - sy(cy + bd / 2)):.1f}" fill="#94a3b8"/>'
                )
    # Drone trails
    trails = report.get("svg_data", {}).get("trails", {})
    for d_id in (1, 2, 3):
        pts = trails.get(str(d_id), [])
        if len(pts) >= 2:
            pstr = " ".join(f"{sx(x):.1f},{sy(y):.1f}" for x, y in pts)
            parts.append(f'<polyline points="{pstr}" fill="none" stroke="{DRONE_HEX[d_id]}" stroke-width="2.2" stroke-opacity="0.9"/>')
            parts.append(f'<circle cx="{sx(pts[0][0]):.1f}" cy="{sy(pts[0][1]):.1f}" r="5" fill="{DRONE_HEX[d_id]}" stroke="#0f172a" stroke-width="1.5"/>')
    # Near-hit markers
    for nh in report.get("svg_data", {}).get("near_hit_pts", []):
        parts.append(
            f'<circle cx="{sx(nh["x"]):.1f}" cy="{sy(nh["y"]):.1f}" r="7" fill="none" stroke="#ef4444" stroke-width="2" stroke-dasharray="3,2"/>'
        )
    parts.append("</svg>")
    return "\n".join(parts)


def write_markdown_report(report: dict, out_md: Path):
    ft = report["flight_time"]
    tk = report["tasks"]
    dr = report["doors"]
    mi = report["multi_drone_interactions"]
    nh = report["near_hits"]
    lines = [
        f"# 3-Drone Collaborative Flight Visualization Report (`seed={report['world_seed']}`)",
        "",
        f"- **Generated:** `{report['generated_at']}`",
        f"- **Controller Params (Speed Test 2 Best — T#23):** `{report['params']}`",
        f"- **Mission Outcome:** `{'ALL 3 DRONES PASSED ZERO-CRASH' if tk['all_drones_succeeded'] else 'PARTIAL / ABORTED'}` (Penalty: `{tk['total_stage_penalty']}`)",
        "",
        "## 1. Key Performance Summary",
        "| Metric | Value |",
        "|---|---|",
        f"| Total Mission Time (Sim / Wall) | `{ft['sim_duration_s']} s` / `{ft['wall_duration_s']} s` (RTF `{ft['avg_rtf']}x`) |",
        f"| Combined Fleet Flight Time | `{ft['fleet_total_flight_time_s']} s` |",
        f"| Tasks / Waypoints Carried | `{tk['total_waypoints_completed']} / {tk['total_waypoints_planned']}` (`{tk['inspection_goals_with_yaw']}` yaw-scan goals) |",
        f"| Rooms Covered | `{tk['rooms_covered']} / {tk['rooms_total']}` (`{tk['area_covered_pct']}%` of floor area) |",
        f"| Total Door Crossings | `{dr['total_crossings']}` across `{dr['unique_doors_used']}` doors (`{dr['total_mutex_waits']}` waits, `{dr['total_wait_time_s']} s` wait) |",
        f"| Single-Drone Door Rule (`<= 1` in door) | `{'PASS' if dr['single_drone_door_rule_passed'] else 'FAIL'}` (max simultaneous: `{dr['max_simultaneous_in_any_door']}`) |",
        f"| 3 Drones in Same Room / Corridor | `{mi['durations_s']['3_same_room']} s` (`{mi['episode_counts']['3_drones_same_room']}` ep) / `{mi['durations_s']['3_same_corridor']} s` (`{mi['episode_counts']['3_drones_same_corridor']}` ep) |",
        f"| 2 Drones in Same Room / Corridor | `{mi['durations_s']['2_same_room']} s` (`{mi['episode_counts']['2_drones_same_room']}` ep) / `{mi['durations_s']['2_same_corridor']} s` (`{mi['episode_counts']['2_drones_same_corridor']}` ep) |",
        f"| Inter-Drone Near-Hits (`< 1.25m` / `< 0.85m`) | `{nh['inter_drone_close_count']}` close / `{nh['inter_drone_critical_count']}` critical (min 3D gap: `{nh['inter_drone_overall_min_m']} m`) |",
        f"| Obstacle Near-Hits (`< 0.45m` no crash) | `{nh['obstacle_near_hit_count']}` |",
        "",
        "## 2. Per-Drone Telemetry",
        "| Drone | Status | WPs | Time (s) | Dist (m) | Avg/Peak Speed | Doors (Waits) | SLAM RMSE (m) | Max Tilt | Min Obs Dist |",
        "|---|---|---|---|---|---|---|---|---|---|",
    ]
    for d in report["drones"]:
        lines.append(
            f"| drone{d['drone_id']} | `{d['status']}` | `{d['wps_completed']}/{d['wps_total']}` | "
            f"`{d['elapsed_s']}` | `{d['distance_m']}` | `{d['avg_speed_mps']}/{d['peak_speed_mps']}` m/s | "
            f"`{d['doors_crossed']}` (`{d['door_waits']}`, {d['door_wait_total_s']}s) | "
            f"`{d['slam_ate_rmse_m']}` | `{d['max_tilt_deg']}°` | `{d['min_obstacle_dist_m']}m` ({d['closest_obstacle']}) |"
        )
    lines += [
        "",
        "## 3. Room & Corridor Co-Occupancy Breakdown",
        "| Room | Type | Size | Visitors | 1-Drone (s) | 2-Drone Shared (s) | 3-Drone Shared (s) |",
        "|---|---|---|---|---|---|---|",
    ]
    for r in mi["per_room_table"]:
        lines.append(
            f"| {r['room_id']} | {r['type']} | {r['size_m']} m | {', '.join(r['visitors']) or '-'} | "
            f"`{r['solo_1d_s']}` | `{r['shared_2d_s']}` | `{r['shared_3d_s']}` |"
        )
    lines += ["", "## 4. Inter-Drone Near-Hit Events (Almost Hit Drones, Zero Collision)"]
    if nh["inter_drone_events"]:
        lines += ["| Pair | Severity | Min 3D (m) | Rotor Tip Gap (m) | Sim Time (s) | Room |", "|---|---|---|---|---|---|"]
        for ev in nh["inter_drone_events"]:
            lines.append(
                f"| {ev['pair']} | {ev['severity']} | `{ev['min_dist_3d_m']}` | `{ev['rotor_gap_m']}` | "
                f"`{ev['t_min']}s` ({ev['t_start']}-{ev['t_end']}s) | {ev['room']} |"
            )
    else:
        lines.append("_No inter-drone approaches below 1.25 m occurred._")
    out_md.write_text("\n".join(lines) + "\n", encoding="utf-8")


def run_recording(args):
    # Isolate DDS strictly to localhost (same as flight_speed_test_2)
    os.environ.setdefault("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    default_domain = 10 + (zlib.crc32(socket.gethostname().encode("utf-8")) % 89)
    os.environ.setdefault("ROS_DOMAIN_ID", str(default_domain))

    import rclpy
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Image
    from px4_msgs.msg import VehicleStatus
    import torch

    from drone_flight.flight_speed_test_2 import DroneFlightTest2

    # 1. Ensure seed=602 world geometry and create run output folder
    ts = datetime.now().strftime("%Y%m%d_%H%M%S")
    run_dir = Path(args.output_dir).expanduser().resolve() if args.output_dir else (ROOT / "viz_runs" / f"flight_viz_{ts}")
    raw_dir = run_dir / "_raw"
    videos_dir = run_dir / "videos"
    raw_dir.mkdir(parents=True, exist_ok=True)
    videos_dir.mkdir(parents=True, exist_ok=True)

    meta = gm.generate_world_file(seed=WORLD_SEED, output_path=ROOT / "world.sdf", quiet=True)
    rooms, types, walls, doors, furniture = meta["rooms"], meta["types"], meta["walls"], meta["doors"], meta["furniture"]

    quality_key = "ultra" if args.hq else args.quality
    interior_w, interior_h, topdown_w, topdown_h, crop_w, crop_h, director_w, director_h, crf = QUALITY_PRESETS[quality_key]
    cam_specs = build_camera_specs(rooms, types, interior_w, interior_h, args.fps, topdown_w, topdown_h)
    viz_world_sdf = run_dir / "world_viz.sdf"
    inject_viz_cameras(ROOT / "world.sdf", viz_world_sdf, cam_specs, disable_shadows=(not args.shadows))
    print(f"=== Flight Visualization Recording (seed={WORLD_SEED}) ===", flush=True)
    print(f"Output Dir : {run_dir}", flush=True)
    print(
        f"Quality    : {quality_key.upper()} (Rooms {interior_w}x{interior_h}, Top-Down {topdown_w}x{topdown_h}, "
        f"Room Overhead {crop_w}x{crop_h}, Director {director_w}x{director_h}, CRF {crf}, {args.fps} sim-FPS, "
        f"shadows {'ON' if args.shadows else 'OFF'})",
        flush=True,
    )
    print(f"Params     : {BEST_TEST2_PARAMS}", flush=True)

    # 2. Subclass DroneFlightTest2 to instrument doorway mutex waits & use world_viz.sdf
    door_events = []
    door_events_lock = threading.Lock()
    yaw_goals_done = {1: 0, 2: 0, 3: 0}

    class VizFlightNode(DroneFlightTest2):
        def _run_drone_route(self, node, steps, door_locks):
            total_wps = sum(len(item[1]) if isinstance(item[0], str) else 1 for item in steps)
            node.wps_total = total_wps
            node.wps_completed = 0
            completed_wps = 0
            for item in steps:
                if isinstance(item[0], str):
                    door_name, wps = item
                    lock = door_locks[door_name]
                else:
                    door_name, wps, lock = None, [item], None

                wait_s = 0.0
                enter_sim_t = 0.0
                if lock is not None:
                    t_req = time.monotonic()
                    node.get_logger().info(f"Drone {node.drone_id} waiting for door '{door_name}'...")
                    lock.acquire()
                    wait_s = time.monotonic() - t_req
                    enter_sim_t = node.get_clock().now().nanoseconds / 1e9
                    node.get_logger().info(f"Drone {node.drone_id} crossing door '{door_name}' (waited {wait_s:.2f}s).")
                try:
                    for wx, wy, wz, wyaw in wps:
                        cmd = (
                            f"cd '{ROS2_WS}' && "
                            "source install/setup.bash && "
                            f"ros2 action send_goal /drone{node.drone_id}/target_setpoint_coordinates "
                            "custom_action_interfaces/action/TargetSetpointCoordinates "
                            f"\"{{x: {wx}, y: {wy}, z: {wz}, yaw: {wyaw}}}\""
                        )
                        try:
                            subprocess.run(cmd, shell=True, executable="/bin/bash", timeout=150)
                        except subprocess.TimeoutExpired:
                            node.goal_status = "fail"
                            node.last_abort_reason = f"timeout(150s) at wp=({wx},{wy},{wz})"
                            node.stage_fail_penalty += 500.0
                            node.total_penalty += 500.0
                        completed_wps += 1
                        if node.goal_status == "success":
                            node.wps_completed = completed_wps
                            if float(wyaw) % 360.0 > 0.0:
                                yaw_goals_done[node.drone_id] += 1
                        if node.goal_status == "fail":
                            remaining = total_wps - completed_wps
                            node.stage_fail_penalty += 500.0 * remaining
                            node.total_penalty += 500.0 * remaining
                            return
                finally:
                    if lock is not None:
                        exit_sim_t = node.get_clock().now().nanoseconds / 1e9
                        lock.release()
                        with door_events_lock:
                            door_events.append({
                                "door": door_name,
                                "drone": f"drone{node.drone_id}",
                                "wait_s": round(wait_s, 2),
                                "t_enter": round(enter_sim_t, 2),
                                "t_exit": round(exit_sim_t, 2),
                                "duration_s": round(max(0.0, exit_sim_t - enter_sim_t), 2),
                            })

    # 3. Dedicated synchronized video + telemetry recorder ROS 2 node with ON-DEMAND room cameras
    class MultiCamRecorderNode(Node):
        def __init__(self, fleet_nodes):
            super().__init__("flight_viz_recorder")
            self.set_parameters([Parameter("use_sim_time", Parameter.Type.BOOL, True)])
            self.fleet_nodes = fleet_nodes
            self.cb_group = ReentrantCallbackGroup()
            self.img_lock = threading.Lock()
            self.gt_lock = threading.Lock()
            self.sub_lock = threading.Lock()
            self.latest_imgs = {}
            self.latest_gt = {}
            self.writers = {}
            self.writer_sizes = {}
            self.standby_frames = {}
            self.recording = False
            self.t0_sim = None
            self.telemetry_rows = []
            self.frames_written = 0

            # Stream catalog: always-on streams (3 FPV + bird's-eye overview) vs on-demand room cameras
            self.always_topics = {
                "drone1_fpv": "/drone_1/image",
                "drone2_fpv": "/drone_2/image",
                "drone3_fpv": "/drone_3/image",
            }
            self.stream_topics = dict(self.always_topics)
            self.stream_spec = {}
            self.room_cam_ids = defaultdict(list)
            for spec in cam_specs:
                sid = spec["id"]
                self.stream_topics[sid] = spec["topic"]
                self.stream_spec[sid] = spec
                if spec["room"] is None:
                    self.always_topics[sid] = spec["topic"]
                else:
                    self.room_cam_ids[int(spec["room"])].append(sid)

            # Subscribe immediately only to always-on streams (3 FPVs + bird's-eye overview)
            self.active_room_subs = {}   # sid -> ROS Subscription
            self.room_last_occupied_t = {}  # room_idx -> last sim-time occupied
            self._last_logged_active_rooms = None
            for sid, topic in self.always_topics.items():
                self.create_subscription(
                    Image, topic, lambda msg, k=sid: self._on_image(k, msg), 5, callback_group=self.cb_group
                )

            # Subscribe to Gazebo ground truth for all 3 drones
            for d_id in (1, 2, 3):
                self.create_subscription(
                    Odometry,
                    f"/evaluation/drone_{d_id}/ground_truth",
                    lambda msg, idx=d_id: self._on_gt(idx, msg),
                    10,
                    callback_group=self.cb_group,
                )

            self.rec_timer = self.create_timer(1.0 / args.fps, self._on_tick, callback_group=self.cb_group)

        def _on_image(self, sid: str, msg):
            bgr = ros_image_to_bgr(msg)
            if bgr is not None:
                with self.img_lock:
                    self.latest_imgs[sid] = bgr

        def _on_gt(self, d_id: int, msg):
            p = msg.pose.pose.position
            v = msg.twist.twist.linear
            q = msg.pose.pose.orientation
            roll = math.atan2(2.0 * (q.w * q.x + q.y * q.z), 1.0 - 2.0 * (q.x * q.x + q.y * q.y))
            pitch = math.asin(max(-1.0, min(1.0, 2.0 * (q.w * q.y - q.z * q.x))))
            spd = math.sqrt(v.x * v.x + v.y * v.y + v.z * v.z)
            with self.gt_lock:
                self.latest_gt[d_id] = {
                    "gt": [round(float(p.x), 3), round(float(p.y), 3), round(float(p.z), 3)],
                    "speed": round(float(spd), 3),
                    "roll_deg": round(math.degrees(roll), 1),
                    "pitch_deg": round(math.degrees(pitch), 1),
                    "room": room_of_point(float(p.x), float(p.y), rooms),
                }

        def sync_room_camera_subscriptions(self, now_sim: float, force_rooms: set[int] | None = None):
            """Turn room cameras ON only when a drone is inside (or within 0.9m of) that room; OFF after 2.0s empty."""
            desired_rooms = set(force_rooms) if force_rooms is not None else set()
            if force_rooms is None:
                with self.gt_lock:
                    gt_copy = dict(self.latest_gt)
                for dp in gt_copy.values():
                    if dp and dp.get("gt"):
                        gx, gy, _ = dp["gt"]
                        desired_rooms.update(rooms_near_point(gx, gy, rooms, prewake_margin_m=0.9))

            for ri in desired_rooms:
                self.room_last_occupied_t[ri] = now_sim

            # Keep a room awake for 2.0s after last drone exits to prevent doorway flicker
            keep_awake_rooms = {
                ri for ri, t_last in self.room_last_occupied_t.items()
                if (now_sim - t_last) <= 2.0
            } | desired_rooms

            desired_sids = set()
            for ri in keep_awake_rooms:
                for sid in self.room_cam_ids.get(ri, []):
                    desired_sids.add(sid)

            with self.sub_lock:
                # Subscribe to newly active rooms -> lazy bridge wakes Gazebo camera
                for sid in sorted(desired_sids - set(self.active_room_subs.keys())):
                    topic = self.stream_topics[sid]
                    self.active_room_subs[sid] = self.create_subscription(
                        Image, topic, lambda msg, k=sid: self._on_image(k, msg), 5, callback_group=self.cb_group
                    )
                # Unsubscribe from empty rooms -> lazy bridge drops Gazebo sub -> Gazebo stops rendering!
                for sid in sorted(set(self.active_room_subs.keys()) - desired_sids):
                    sub = self.active_room_subs.pop(sid)
                    try:
                        self.destroy_subscription(sub)
                    except Exception:
                        pass

            active_rooms_sorted = tuple(sorted(keep_awake_rooms))
            if active_rooms_sorted != self._last_logged_active_rooms:
                self._last_logged_active_rooms = active_rooms_sorted
                r_lbl = ", ".join(f"R{r}" for r in active_rooms_sorted) or "none"
                self.get_logger().info(
                    f"[On-Demand Cams] Active rooms: [{r_lbl}] ({len(self.active_room_subs)}/{len(cam_specs) - 1} room cams ON)"
                )

        def _get_standby_frame(self, sid: str, w: int, h: int, t_rel: float) -> np.ndarray:
            """Lightweight frame written while a room camera is asleep (zero Gazebo render cost)."""
            base = self.standby_frames.get(sid)
            if base is None:
                spec = self.stream_spec.get(sid, {})
                title = spec.get("title", sid)
                canvas = np.full((h, w, 3), (14, 18, 28), dtype=np.uint8)
                cv2.putText(canvas, title, (16, h // 2 - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (180, 195, 215), 1, cv2.LINE_AA)
                cv2.putText(canvas, "CAMERA STANDBY — Room Empty (auto-activates when drone enters)",
                            (16, h // 2 + 14), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (110, 130, 155), 1, cv2.LINE_AA)
                self.standby_frames[sid] = canvas
                base = canvas
            # If we already captured a real view of this room earlier, show a dimmed snapshot + standby pill
            live_prev = self.latest_imgs.get(sid)
            if live_prev is not None:
                if live_prev.shape[1] != w or live_prev.shape[0] != h:
                    live_prev = cv2.resize(live_prev, (w, h))
                fr = (live_prev * 0.35).astype(np.uint8)
                return draw_hud_banner(fr, f"STANDBY (Room Empty) | t={t_rel:5.1f}s", "Camera off in Gazebo to preserve RTF", (100, 116, 139))
            fr = base.copy()
            cv2.putText(fr, f"t={t_rel:5.1f}s", (16, h - 14), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (90, 110, 135), 1, cv2.LINE_AA)
            return fr

        def start_recording(self):
            self.t0_sim = self.get_clock().now().nanoseconds / 1e9
            self.recording = True
            self.get_logger().info(f"Multi-camera recording STARTED at t_sim={self.t0_sim:.2f}s")

        def stop_recording(self):
            self.recording = False
            with self.sub_lock:
                for sub in list(self.active_room_subs.values()):
                    try:
                        self.destroy_subscription(sub)
                    except Exception:
                        pass
                self.active_room_subs.clear()
            with self.img_lock:
                for w_obj in self.writers.values():
                    w_obj.release()
                self.writers.clear()
            self.get_logger().info(f"Multi-camera recording STOPPED ({self.frames_written} synchronized ticks).")

        def _on_tick(self):
            if not self.recording:
                return
            now_sim = self.get_clock().now().nanoseconds / 1e9
            t_rel = max(0.0, now_sim - (self.t0_sim or now_sim))

            # Dynamically turn room cameras ON/OFF based on live drone positions
            self.sync_room_camera_subscriptions(now_sim)

            # Snapshot telemetry
            d_snap = {}
            with self.gt_lock:
                for d_id in (1, 2, 3):
                    entry = dict(self.latest_gt.get(d_id, {}))
                    coords = self.fleet_nodes[d_id - 1].get_coords()
                    if coords is not None:
                        _, _, _, _, su, sv, sg = coords
                        entry["slam"] = [round(float(su), 3), round(float(sv), 3), round(float(sg), 3)]
                    d_snap[str(d_id)] = entry
            self.telemetry_rows.append({"t_sim": round(t_rel, 3), "drones": d_snap})

            with self.sub_lock:
                active_sids = set(self.always_topics.keys()) | set(self.active_room_subs.keys())

            # Write one synchronized frame for EVERY stream (live when ON, lightweight standby when OFF)
            with self.img_lock:
                for sid in self.stream_topics:
                    spec = self.stream_spec.get(sid)
                    is_on = sid in active_sids
                    img = self.latest_imgs.get(sid) if is_on else None

                    if sid not in self.writers:
                        if img is not None:
                            h, w = img.shape[:2]
                        elif spec is not None:
                            w, h = int(spec["width"]), int(spec["height"])
                        else:
                            # FPV camera hasn't arrived yet
                            continue
                        self.writer_sizes[sid] = (w, h)
                        self.writers[sid] = open_temp_writer(raw_dir / f"{sid}.avi", w, h, args.fps)

                    tw, th = self.writer_sizes[sid]
                    if img is None:
                        out_img = self._get_standby_frame(sid, tw, th, t_rel)
                    else:
                        out_img = cv2.resize(img, (tw, th)) if (img.shape[1] != tw or img.shape[0] != th) else img
                    self.writers[sid].write(out_img)
            self.frames_written += 1

    # 4. Initialize ROS 2 nodes & launch 3-drone stack
    rclpy.init()
    fleet = [
        VizFlightNode(drone_id=i, n_drones=3, no_gui=(not args.gui), n_calls=1, only_stage=3)
        for i in (1, 2, 3)
    ]
    fleet[0].fleet_nodes = fleet
    for node in fleet:
        node.world_sdf_path = viz_world_sdf
        node.world_spawns = [(sp.x, sp.y, 0.0, sp.yaw) for sp in meta["spawns"]]
        node.v_max = BEST_TEST2_PARAMS["v_max"]
        node.kr = BEST_TEST2_PARAMS["kr"]
        node.kd = BEST_TEST2_PARAMS["kd"]
        node.kdelta = BEST_TEST2_PARAMS["kdelta"]
        node.kndrone = BEST_TEST2_PARAMS["kndrone"]
        node.kddrone = BEST_TEST2_PARAMS["kddrone"]
        node.n_drones = 3
        node.active = True

    recorder = MultiCamRecorderNode(fleet)
    executor = MultiThreadedExecutor(num_threads=8)
    for node in fleet:
        executor.add_node(node)
    executor.add_node(recorder)

    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    slam = sim = agent = None
    wall_t0 = time.monotonic()
    sim_duration_s = 0.0
    try:
        print("[1/4] Starting 3-drone SLAM stack...", flush=True)
        slam = fleet[0].start_slam(3)
        if not fleet[0].wait_for_slam_ready(slam, 3, timeout=120.0):
            raise RuntimeError("SLAM stack failed to become ready.")

        print("[2/4] Starting Gazebo Harmonic (with 13 viz cameras + 3 drone FPVs) & PX4 SITL...", flush=True)
        sim, sim_state = fleet[0].start_sim(3)
        if not fleet[0].wait_for_sim_process_ready(sim, sim_state, 3, timeout=150.0):
            raise RuntimeError("Gazebo / PX4 SITL failed to become ready.")

        print("[3/4] Starting MicroXRCEAgent & waiting for telemetry + camera feeds...", flush=True)
        agent = fleet[0].start_UXRCE_DDS_agent()
        if not fleet[0].wait_for_sim_ready(fleet, slam, sim, agent, timeout=120.0):
            raise RuntimeError("PX4 / SLAM / OctoMap telemetry timed out.")

        # Wake ONLY the spawn room cameras (R2) + always-on feeds (3 FPVs + top-down overview)
        now_sim_boot = recorder.get_clock().now().nanoseconds / 1e9
        recorder.sync_room_camera_subscriptions(now_sim_boot, force_rooms={2})
        initial_expected = set(recorder.always_topics.keys()) | set(recorder.room_cam_ids.get(2, []))
        cam_deadline = time.monotonic() + 20.0
        while time.monotonic() < cam_deadline:
            with recorder.img_lock:
                ready_cams = initial_expected & set(recorder.latest_imgs.keys())
            if len(ready_cams) >= len(initial_expected):
                break
            time.sleep(0.3)
        print(
            f"      Initial cameras online: {len(ready_cams)}/{len(initial_expected)} "
            "(other 10 room cameras stay OFF until drones enter). Starting 3-drone mission!",
            flush=True,
        )

        time.sleep(2.0)
        wall_t0 = time.monotonic()
        recorder.start_recording()
        fleet[0].run_mission(fleet)
        time.sleep(1.5)  # Capture final hover moment
        sim_duration_s = max(0.0, (recorder.get_clock().now().nanoseconds / 1e9) - (recorder.t0_sim or 0.0))
        recorder.stop_recording()
    finally:
        wall_elapsed_s = time.monotonic() - wall_t0
        for node in fleet:
            node.active = False
            node.monitoring_collisions = False
        fleet[0]._kill_proc(slam)
        fleet[0]._kill_proc(agent)
        fleet[0]._kill_proc(sim)
        for node in fleet:
            node.destroy_node()
        recorder.destroy_node()
        rclpy.try_shutdown()

    # 5. Save raw telemetry, build derived videos & comprehensive mission report
    print("[4/4] Processing videos & generating mission analytics report...", flush=True)
    with open(run_dir / "telemetry.jsonl", "w", encoding="utf-8") as tf:
        for row in recorder.telemetry_rows:
            tf.write(json.dumps(row) + "\n")

    drone_summaries = [
        {
            "drone_id": node.drone_id,
            "status": node.goal_status,
            "wps_completed": node.wps_completed,
            "wps_total": node.wps_total,
            "yaw_goals_completed": yaw_goals_done[node.drone_id],
            "elapsed_s": round(node.stage_elapsed_time, 2),
            "clearance_penalty": round(node.stage_clearance_penalty, 3),
            "fail_penalty": round(node.stage_fail_penalty, 1),
            "total_penalty": round(node.total_penalty, 3),
            "abort_reason": node.last_abort_reason,
        }
        for node in fleet
    ]

    manifest_entries = build_derived_videos(
        raw_dir, videos_dir, cam_specs, recorder.telemetry_rows, rooms, types, args.fps,
        interior_w, interior_h, crop_w=crop_w, crop_h=crop_h, director_w=director_w, director_h=director_h, crf=crf,
    )
    report = compute_mission_report(
        recorder.telemetry_rows, door_events, drone_summaries, rooms, types, walls, doors, furniture,
        wall_elapsed_s=wall_elapsed_s, sim_duration_s=sim_duration_s,
    )
    svg_map = render_svg_map(rooms, types, walls, doors, furniture, report)
    report["svg_map"] = svg_map

    (run_dir / "report.json").write_text(json.dumps(report, indent=2), encoding="utf-8")
    (run_dir / "manifest.json").write_text(
        json.dumps({"run_name": run_dir.name, "seed": WORLD_SEED, "fps": args.fps, "videos": manifest_entries}, indent=2),
        encoding="utf-8",
    )
    write_markdown_report(report, run_dir / "report.md")

    # Clean up temporary raw MJPG intermediates unless --keep-raw is passed
    if not args.keep_raw:
        shutil.rmtree(raw_dir, ignore_errors=True)

    print("=" * 72, flush=True)
    print(f" Visualization Run Complete! Saved {len(manifest_entries)} synchronized videos to:", flush=True)
    print(f"   {run_dir}", flush=True)
    print(f" Report : {run_dir / 'report.md'} & {run_dir / 'report.json'}", flush=True)
    print(f" Launch Web Visualizer:", flush=True)
    print(f"   python3 visualize_flight_dashboard.py --run '{run_dir}'", flush=True)
    print("=" * 72, flush=True)

    if args.serve:
        subprocess.run([sys.executable, str(ROOT / "visualize_flight_dashboard.py"), "--run", str(run_dir)])


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--gui", action="store_true", help="Show Gazebo GUI window during recording (default: headless)")
    parser.add_argument("--quality", choices=("low", "medium", "high", "ultra"), default="high",
                        help="Video resolution & H.264 quality preset (default: high = 960x540 rooms, 1600x1200 top-down, 720p director, CRF 17)")
    parser.add_argument("--hq", action="store_true", help="Shortcut for --quality ultra (1280x720 rooms, 1920x1440 top-down, CRF 15)")
    parser.add_argument("--fps", type=int, default=12, help="Synchronized video recording FPS in sim-time (default: 12)")
    parser.add_argument("--shadows", action="store_true", help="Keep Gazebo dynamic shadows enabled (slower RTF, richer lighting)")
    parser.add_argument("--output-dir", type=str, default=None, help="Custom output folder (default: viz_runs/flight_viz_<ts>)")
    parser.add_argument("--keep-raw", action="store_true", help="Keep temporary raw AVI files after MP4 transcoding")
    parser.add_argument("--serve", action="store_true", help="Automatically start the local web dashboard after recording")
    args = parser.parse_args()
    run_recording(args)


if __name__ == "__main__":
    main()
