"""Write the labelled Mission Control viewer fixture: python3 viewer_fixture.py [--out DIR] [--points N]

The fixture checks how the viewer handles 3D clouds, poses, occupancy, cameras and
registered images while no live producer exists. Everything geometric or optical
in it is synthetic and labelled `source_kind: fixture`:

- Events come from the team's own mock runs (collaboration_example and strategy_race).
- Pose validity is decided by shared_mapping.accept_pose (feature 2), using synthetic
  odometry and transforms. Cloud and grid metadata go through cloud_from_message and
  grid_from_message, so they keep the same fields as the mapping contract.
- The cloud is a four-room box layout sampled as XYZ points with gaps; camera frames
  are generated test patterns, not camera footage.

It never stands in for live telemetry. A real recording needs a ROS recorder that
writes the same mission-recording-v1 fields (see MISSION_CONTROL.md).
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from random import Random
import struct
import zlib

import collaboration_example
from mission_models import Point3, Stamp
from shared_mapping import FrameTransform, accept_pose, cloud_from_message, grid_from_message, pose_reading_from_odometry
from strategy_race import DYNAMIC_BASELINE, fixture, race_trace

FIXTURE_NAME = "fixture-four-room"
FIXTURE_VERSION = 6
PROFILE = "ros_slam"
NAMESPACES = {"uav-1": "drone1", "uav-2": "drone2", "uav-3": "drone3"}
ODOM_ORIGIN = {"uav-1": (1.0, 1.0), "uav-2": (1.5, 1.6), "uav-3": (2.0, 1.0)}  # map <- droneN/odom
WALL_H = 2.4
# Four rooms (x0, y0, x1, y1) in metres and doorway gaps in walls. Fixture layout only.
ROOMS = {"hall": (0, 0, 6, 5), "gallery": (6, 0, 12, 5), "office": (0, 5, 6, 10), "store": (6, 5, 12, 10)}
DOORS = {"door-gallery": ("x", 6.0, 2.0, 3.0), "door-office": ("y", 5.0, 2.0, 3.0),
         "door-store": ("y", 5.0, 8.0, 9.0), "door-office-store": ("x", 6.0, 7.0, 8.0)}
CENTRES = {name: ((r[0] + r[2]) / 2, (r[1] + r[3]) / 2) for name, r in ROOMS.items()}
# Doorway waypoints so recorded paths never pass through a wall.
DOOR_POINTS = {("hall", "gallery"): (6.0, 2.5), ("hall", "office"): (2.5, 5.0), ("gallery", "store"): (8.5, 5.0),
               ("office", "store"): (6.0, 7.5)}
ROUTES = {"uav-1": ["hall", "office", "store"], "uav-2": ["hall", "gallery", "store"],
          "uav-3": ["hall", "gallery", "hall", "office"]}


# ---------- Geometry ----------
def wall_segments():
    """Wall lines (axis, fixed coordinate, start, end) with doorway gaps removed."""
    walls = [("y", 0.0, 0.0, 12.0), ("y", 10.0, 0.0, 12.0), ("x", 0.0, 0.0, 10.0), ("x", 12.0, 0.0, 10.0),
             ("x", 6.0, 0.0, 10.0), ("y", 5.0, 0.0, 12.0)]
    pieces = []
    for axis, fixed, start, end in walls:
        cuts = sorted((d[2], d[3]) for d in DOORS.values() if d[0] == axis and d[1] == fixed)
        cursor = start
        for low, high in cuts:
            if low > cursor:
                pieces.append((axis, fixed, cursor, low))
            cursor = max(cursor, high)
        if cursor < end:
            pieces.append((axis, fixed, cursor, end))
    return pieces


def observed(x: float, y: float, revision: int) -> bool:
    """Which parts were scanned. Revision 1 misses the store; revision 2 leaves a gap in the far store wall."""
    if revision == 1:
        return not (x > 6.0 and y > 5.0)
    return not (x > 10.5 and y > 8.0)


def cloud_points(revision: int, spacing: float, seed: int = 4) -> list:
    rng = Random(seed + revision)
    points = []

    def add(x, y, z):
        if not observed(x, y, revision):
            return
        drift = 0.18 if revision == 1 and y > 5.0 else 0.0  # Revision 2 is the loop-closure correction.
        points.append((x + drift + rng.gauss(0, 0.01), y + rng.gauss(0, 0.01), z + rng.gauss(0, 0.01)))

    for axis, fixed, start, end in wall_segments():
        steps = max(1, int((end - start) / spacing))
        for i in range(steps + 1):
            along = start + i * (end - start) / steps
            for k in range(int(WALL_H / spacing) + 1):
                z = k * spacing
                if rng.random() < 0.08:
                    continue  # Small sampling gaps, as in a real scan.
                add(fixed, along, z) if axis == "x" else add(along, fixed, z)
    floor = spacing * 3
    for i in range(int(12 / floor)):
        for j in range(int(10 / floor)):
            add(i * floor, j * floor, 0.0)
    for name, (cx, cy) in CENTRES.items():  # One table-sized box per room.
        for i in range(12):
            for j in range(8):
                add(cx - 0.6 + i * 0.1, cy + 0.8 + j * 0.1, 0.75)
    return points


def write_cloud(path: Path, points: list) -> list:
    path.write_bytes(b"".join(struct.pack("<3f", *p) for p in points))
    lows = [min(p[i] for p in points) for i in range(3)]
    highs = [max(p[i] for p in points) for i in range(3)]
    return [[round(v, 3) for v in lows], [round(v, 3) for v in highs]]


def occupancy(revision: int, resolution: float = 0.2) -> tuple:
    width, height = int(12 / resolution), int(10 / resolution)
    cells = [-1] * (width * height)
    walls = wall_segments()
    for row in range(height):
        for col in range(width):
            x, y = (col + 0.5) * resolution, (row + 0.5) * resolution
            if not observed(x, y, revision):
                continue
            near_wall = any((abs(x - fixed) < resolution and start <= y <= end) if axis == "x"
                            else (abs(y - fixed) < resolution and start <= x <= end) for axis, fixed, start, end in walls)
            cells[row * width + col] = 100 if near_wall else 0
    return width, height, cells


# ---------- Poses through feature 2 ----------
def waypoints(uav: str) -> list:
    offset = 0.5 * (list(NAMESPACES).index(uav) - 1)  # Keeps UAVs in the same room apart; doorways stay central.
    rooms = ROUTES[uav]
    points = [(CENTRES[rooms[0]][0] + offset, CENTRES[rooms[0]][1] - 1.0)]
    for previous, room in zip(rooms, rooms[1:]):
        points.append(DOOR_POINTS.get((previous, room)) or DOOR_POINTS[(room, previous)])
        points.append((CENTRES[room][0] + offset, CENTRES[room][1] - 0.8))
    return points


def route_point(uav: str, t: float, end: float, hold: tuple | None = None) -> tuple:
    """Position along the fixture route. `hold` (start, stop) pauses progress, e.g. while a doorway is blocked."""
    if hold:
        paused = max(0.0, min(t, hold[1]) - hold[0])
        t, end = t - paused, end - (hold[1] - hold[0])
    points = waypoints(uav)
    s = min(1.0, t / max(end, 0.1)) * (len(points) - 1)
    i = min(int(s), len(points) - 2)
    f = s - i
    (x0, y0), (x1, y1) = points[i], points[i + 1]
    return x0 + (x1 - x0) * f, y0 + (y1 - y0) * f, 1.2


def pose_samples(clock: str, end: float, gaps: dict, missing_transform: dict, holds: dict) -> list:
    samples = []
    for uav, namespace in NAMESPACES.items():
        sequence = 0
        t = 0.5
        while t <= end + 1e-9:
            gap = gaps.get(uav)
            if gap and gap[0] <= t < gap[1]:
                t = round(t + 0.5, 3)
                continue  # No odometry arrives while contact is lost.
            sequence += 1
            mx, my, mz = route_point(uav, t, end, holds.get(uav))
            ox, oy = ODOM_ORIGIN[uav]
            sec = int(t)
            message = {"type": "nav_msgs/msg/Odometry",
                       "header": {"frame_id": f"{namespace}/odom", "stamp": {"sec": sec, "nanosec": int(round((t - sec) * 1e9))}},
                       "child_frame_id": f"{namespace}/base_link",
                       "pose": {"pose": {"position": {"x": mx - ox, "y": my - oy, "z": mz},
                                         "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0}},
                                "covariance": [0.0] * 36}}
            reading = pose_reading_from_odometry(message, namespace, "kiss_icp", clock, sequence)
            transform = None
            if not (uav in missing_transform and t >= missing_transform[uav]):
                transform = FrameTransform("map", f"{namespace}/odom", Point3(ox, oy, 0.0), (0.0, 0.0, 0.0, 1.0),
                                           Stamp(t, clock), "slam_backend")
            result = accept_pose(PROFILE, reading, transform)
            shared = result.shared_pose
            samples.append({
                "uav": uav, "producer": reading.producer, "sequence": sequence,
                "acquired_at": {"seconds": t, "clock_id": clock}, "received_at": {"seconds": round(t + 0.05, 3), "clock_id": clock},
                "raw_frame": reading.frame_id, "reason": result.reason,
                "shared": None if shared is None else {"frame_id": shared.frame_id,
                                                       "position": [round(shared.position.x, 3), round(shared.position.y, 3), round(shared.position.z, 3)],
                                                       "quaternion_xyzw": list(shared.quaternion_xyzw)}})
            t = round(t + 0.5, 3)
    return samples


def corrected_paths(samples: list, at: float, clock: str, revision: int) -> list:
    paths = []
    for uav in NAMESPACES:
        points = [[s["acquired_at"]["seconds"], *s["shared"]["position"]] for s in samples
                  if s["uav"] == uav and s["shared"] and s["acquired_at"]["seconds"] <= at]
        if points:
            paths.append({"uav": uav, "frame_id": "map", "stamp": {"seconds": at, "clock_id": clock},
                          "upstream_revision": revision, "points": points})
    return paths


# ---------- Camera test patterns ----------
FONT = {  # 3x5 glyphs for the fixture label.
    "F": "111100110100100", "I": "111010010010111", "X": "101101010101101", "T": "111010010010010", "U": "101101101101111",
    "R": "110101110101101", "E": "111100110100111", "S": "111100111001111", ".": "000000000000010", " ": "000000000000000",
    "0": "111101101101111", "1": "010110010010111", "2": "111001111100111", "3": "111001111001111", "4": "101101111001001",
    "5": "111100111001111", "6": "111100111101111", "7": "111001001001001", "8": "111101111101111", "9": "111101111001111",
}


def png(width: int, height: int, pixels: bytearray) -> bytes:
    rows = b"".join(b"\0" + bytes(pixels[y * width * 3:(y + 1) * width * 3]) for y in range(height))
    chunk = lambda kind, data: struct.pack(">I", len(data)) + kind + data + struct.pack(">I", zlib.crc32(kind + data) & 0xffffffff)
    return (b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0))
            + chunk(b"IDAT", zlib.compress(rows, 9)) + chunk(b"IEND", b""))


def test_pattern(uav_index: int, t: float, width: int = 160, height: int = 120) -> bytes:
    hue = [(205, 214, 224), (232, 214, 196), (204, 226, 208)][uav_index % 3]
    pixels = bytearray(width * height * 3)
    for y in range(height):
        for x in range(width):
            checker = ((x // 20) + (y // 20)) % 2
            shade = 0.82 + 0.18 * checker - 0.25 * (y / height)
            i = (y * width + x) * 3
            pixels[i:i + 3] = bytes(int(c * shade) for c in hue)
    bar = int((t % 10) / 10 * width)  # Frame clock bar along the bottom.
    for y in range(height - 8, height):
        for x in range(bar):
            pixels[(y * width + x) * 3:(y * width + x) * 3 + 3] = b"\xff\x60\x4d"
    label = f"FIXTURE U{uav_index + 1} T{t:.1f}S"
    for n, char in enumerate(label):
        glyph = FONT.get(char, FONT[" "])
        for gy in range(5):
            for gx in range(3):
                if glyph[gy * 3 + gx] == "1":
                    for dy in range(2):
                        for dx in range(2):
                            px, py = 6 + n * 8 + gx * 2 + dx, 6 + gy * 2 + dy
                            if px < width:
                                pixels[(py * width + px) * 3:(py * width + px) * 3 + 3] = b"\x11\x11\x11"
    return bytes(png(width, height, pixels))


def camera(folder: Path, sim_id: str, uav: str, clock: str, times: list, calibrated: bool, recorded: bool = True) -> dict:
    index = list(NAMESPACES).index(uav)
    frames = []
    for t in times if recorded else []:
        name = f"cam-{sim_id}-{uav}-{int(round(t * 10)):04d}.png"
        (folder / name).write_bytes(test_pattern(index, t))
        frames.append({"acquired_at": {"seconds": t, "clock_id": clock}, "received_at": {"seconds": round(t + 0.1, 3), "clock_id": clock},
                       "payload": name, "width": 160, "height": 120})
    namespace = NAMESPACES[uav]
    calibration = None
    if calibrated:
        # Camera looks along base +x: optical z = base x, optical x = -base y, optical y = -base z.
        calibration = {"width": 160, "height": 120, "fx": 110.0, "fy": 110.0, "source": "fixture calibration (not measured)",
                       "base_to_camera": {"translation": [0.1, 0.0, 0.0], "quaternion_xyzw": [-0.5, 0.5, -0.5, 0.5]}}
    return {"uav": uav, "camera_id": f"{namespace}/rgb_camera", "kind": "rgb", "producer": "fixture-camera",
            "topic": f"/{namespace}/camera/image_raw (fixture)", "recorded": recorded, "stale_after_s": 1.5,
            "calibration": calibration, "frames": frames}


# ---------- Recording ----------
def map_block(folder: Path, sim_id: str, clock: str, end: float, samples: list, spacing: float, grid: bool) -> dict:
    clouds, revisions = [], [(1, round(min(1.0, end / 4), 1)), (2, round(end / 2, 1))]
    for sequence, (revision, at) in enumerate(revisions, start=1):
        name = f"cloud-r{revision}.xyz32"
        points = cloud_points(revision, spacing)
        bounds = write_cloud(folder / name, points)  # Same synthetic layout for every simulation.
        sec = int(at)
        update = cloud_from_message({"type": "sensor_msgs/msg/PointCloud2", "topic": "/map/cloud",
                                     "header": {"frame_id": "map", "stamp": {"sec": sec, "nanosec": int(round((at - sec) * 1e9))}},
                                     "width": len(points), "height": 1}, "slam_backend", clock, sequence, name, revision)
        clouds.append({"producer": update.source.producer, "topic": update.source.topic, "frame_id": update.source.frame_id,
                       "stamp": {"seconds": update.source.acquired_at.seconds, "clock_id": clock}, "sequence": sequence,
                       "upstream_revision": update.source.upstream_revision, "point_count": update.point_count, "payload": name,
                       "encoding": "float32-xyz-le", "bounds": bounds,
                       "note": "Fixture cloud. Revision 2 corrects drift in the north rooms (loop-closure style)." if revision == 2
                       else "Fixture cloud before correction; the store is not yet observed."})
    grids = []
    if grid:
        width, height, cells = occupancy(2)
        name = "grid-r2.json"
        (folder / name).write_text(json.dumps({"data": cells}))
        at = revisions[1][1]
        sec = int(at)
        update = grid_from_message({"type": "nav_msgs/msg/OccupancyGrid", "topic": "/projected_map",
                                    "header": {"frame_id": "map", "stamp": {"sec": sec, "nanosec": int(round((at - sec) * 1e9))}},
                                    "info": {"resolution": 0.2, "width": width, "height": height,
                                             "origin": {"position": {"x": 0.0, "y": 0.0, "z": 0.0},
                                                        "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0}}}},
                                   "octomap_server", clock, 1, name, 2)
        grids.append({"producer": update.source.producer, "topic": update.source.topic, "frame_id": update.source.frame_id,
                      "stamp": {"seconds": at, "clock_id": clock}, "resolution_m": update.resolution_m, "width_cells": width,
                      "height_cells": height, "origin": [0.0, 0.0, 0.0], "payload": name})
    regions = []
    for door, (axis, fixed, low, high) in DOORS.items():
        lo = [fixed - 0.25, low, 0.0] if axis == "x" else [low, fixed - 0.25, 0.0]
        hi = [fixed + 0.25, high, 2.0] if axis == "x" else [high, fixed + 0.25, 2.0]
        regions.append({"id": door, "frame_id": "map", "min": lo, "max": hi, "source": "fixture layout (evaluation only)"})
    return {"frame_id": "map", "clouds": clouds, "paths": corrected_paths(samples, revisions[0][1], clock, 1) + corrected_paths(samples, revisions[1][1], clock, 2),
            "grids": grids, "regions": regions}


def transforms(missing: dict, clock: str) -> list:
    out = []
    for uav, namespace in NAMESPACES.items():
        if uav in missing:
            out.append({"uav": uav, "status": "missing", "chain": [f"{namespace}/odom", f"{namespace}/base_link"],
                        "reason": f"No transform map <- {namespace}/odom after {missing[uav]} s; shared pose unavailable (shared_mapping.accept_pose)"})
        else:
            out.append({"uav": uav, "status": "available", "chain": ["map", f"{namespace}/odom", f"{namespace}/base_link", f"{namespace}/lidar_link"],
                        "reason": "map <- odom supplied at each pose time (fixture transform)"})
    return out


def simulation(folder: Path, sim_id: str, label: str, run: str, events: list, spacing: float, *, gaps=None,
               missing_transform=None, holds=None, cameras=(), grid=False, registered=False, result=None, objective="",
               notes=()) -> dict:
    clock = f"simulation:{run}"
    end = max(e["time_s"] for e in events)
    samples = pose_samples(clock, end, gaps or {}, missing_transform or {}, holds or {})
    record = {"id": sim_id, "label": label, "run": run, "clock_id": clock, "uavs": list(NAMESPACES), "objective": objective,
              "events": events, "end_s": end, "pose_stale_after_s": 1.5, "result": result,
              "map": map_block(folder, sim_id, clock, end, samples, spacing, grid), "poses": samples,
              "transforms": transforms(missing_transform or {}, clock),
              "cameras": [camera(folder, sim_id, uav, clock, times, calibrated, recorded) for uav, times, calibrated, recorded in cameras],
              "camera_profile": "Fixture camera profile. The inspected ROS 3D-LiDAR drone has no camera; uav-3 has none here.",
              "registered_images": [], "notes": list(notes)}
    if registered:
        name = f"reg-{sim_id}-1.png"
        (folder / name).write_bytes(test_pattern(1, 3.0))
        record["registered_images"] = [
            {"id": "reg-1", "producer": "fixture-registration (not a mapping output)", "camera_id": "drone2/rgb_camera", "uav": "uav-2",
             "frame_acquired_at": {"seconds": 3.0, "clock_id": clock}, "pose_acquired_at": {"seconds": 3.0, "clock_id": clock},
             "calibration_ref": "fixture calibration", "corners_map": [[8.0, 0.02, 0.4], [10.0, 0.02, 0.4], [10.0, 0.02, 1.9], [8.0, 0.02, 1.9]],
             "payload": name},
            {"id": "reg-2", "producer": "fixture-registration (not a mapping output)", "camera_id": "drone1/rgb_camera", "uav": "uav-1",
             "frame_acquired_at": {"seconds": 4.0, "clock_id": clock}, "pose_acquired_at": {"seconds": 4.6, "clock_id": clock},
             "calibration_ref": None, "corners_map": [[0.02, 6.0, 0.4], [0.02, 8.0, 0.4], [0.02, 8.0, 1.9], [0.02, 6.0, 1.9]],
             "payload": name}]
    return record


def write_fixture(directory: Path, spacing: float = 0.07, name: str = FIXTURE_NAME) -> Path:
    folder = directory / name
    folder.mkdir(parents=True, exist_ok=True)
    handoff = collaboration_example.handoff_run().scheduler.events
    offline = collaboration_example.offline_run().scheduler.events
    blocked = race_trace(DYNAMIC_BASELINE, fixture("blocked", 0), 2.0)
    every = lambda end, step=1.0, stop=None: [round(i * step, 3) for i in range(1, int((stop or end) / step) + 1)]
    sims = [
        simulation(folder, "handoff", "Teammate handoff", "collab-handoff", handoff, spacing, grid=True, registered=True,
                   cameras=[("uav-1", every(7.5, 0.5), True, True), ("uav-2", every(7.5, 0.5, 4.0), False, True)],
                   objective="Locate and verify one candidate (collaboration_example mock)",
                   notes=["Events from collaboration_example.handoff_run (feature 5 mock).",
                          "uav-2 camera frames stop at 4.0 s so the feed becomes stale."]),
        simulation(folder, "offline", "Contact loss and abort", "collab-offline", offline, spacing,
                   gaps={"uav-1": (3.0, 6.0)}, missing_transform={"uav-3": 4.0},
                   cameras=[("uav-1", [t for t in every(13.0) if not 3.0 <= t < 6.0], True, True), ("uav-2", [], False, False)],
                   objective="Survey with a contact gap, then Abort (collaboration_example mock)",
                   notes=["Events from collaboration_example.offline_run (feature 5 mock).",
                          "uav-1 sends no pose or frames from 3 to 6 s. uav-3 loses its map transform at 4 s.",
                          "uav-2 advertises a camera whose frames were not recorded."]),
        simulation(folder, "race-blocked", "Blocked doorway race", "race-blocked/0", blocked["events"], spacing,
                   missing_transform={"uav-3": 0.0}, holds={"uav-2": (1.5, 10.5)}, result=blocked["result"],
                   objective="Inspect all four rooms with no unresolved incident (strategy_race mock)",
                   notes=["Events from strategy_race.race_trace(Dynamic roles, blocked/0) (feature 7 mock).",
                          "No camera in this profile. uav-3 never has a map transform, so it appears only in the fleet list.",
                          "The synthetic uav-2 path waits in the hall while door-gallery is restricted (2 to 10 s)."]),
    ]
    manifest = {"format": "mission-recording-v1", "recording_id": name, "fixture_version": FIXTURE_VERSION,
                "title": "Viewer fixture · four-room layout", "source_kind": "fixture",
                "notice": "Synthetic geometry, poses and camera test patterns produced by viewer_fixture.py to check the viewer. "
                          "Events come from the team's mock runs. Nothing here is live telemetry or real camera footage.",
                "simulations": sims}
    (folder / "recording.json").write_text(json.dumps(manifest, indent=1, allow_nan=False) + "\n", encoding="utf-8")
    return folder


def ensure_fixture(directory: Path) -> Path:
    """Create the fixture once (or after a fixture version change)."""
    manifest = directory / FIXTURE_NAME / "recording.json"
    try:
        if json.loads(manifest.read_text()).get("fixture_version") == FIXTURE_VERSION:
            return manifest.parent
    except (OSError, ValueError):
        pass
    return write_fixture(directory)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--out", type=Path, default=Path(__file__).resolve().parent / "mission_runs" / "recordings")
    parser.add_argument("--points", type=int, help="Write an extra large-cloud recording with about this many points per revision")
    args = parser.parse_args()
    folder = write_fixture(args.out)
    print(f"FIXTURE (synthetic, not live): wrote {folder}")
    if args.points:
        # Point count grows with 1/spacing^2 on the walls; 25k points at 0.07 m.
        spacing = max(0.004, 0.07 * math.sqrt(25000 / args.points))
        large = write_fixture(args.out, spacing, f"{FIXTURE_NAME}-large")
        size = (large / "cloud-r2.xyz32").stat().st_size // 12
        print(f"FIXTURE (synthetic, not live): wrote {large} with {size} points in revision 2")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
