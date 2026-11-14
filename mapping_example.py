"""Replay a small mock shared-mapping sequence and print the result.

Run from the repository root: python3 mapping_example.py
Every input is a hand-written mock shaped like the ROS messages. No ROS or UAV is involved.
"""
from __future__ import annotations

from math import sqrt

from generate_world import Settings, generate_layout
from mission_models import EvidenceOrigin, Point3, Provenance, Stamp
from shared_mapping import (
    ActivityReport, FrameTransform, SharedMapView, add_rooms, cloud_from_message,
    grid_from_message, pose_reading_from_odometry, replay, rooms_from_layout,
)

CLOCK = "simulation:example-run"
LAYOUT_SEED = 7
ROOM = f"seed-{LAYOUT_SEED}:room-7"
OWNERS = {"pose": "kiss_icp", "cloud": "slam_backend", "grid": "octomap_server",
          "survey": "mock-search", "inspection": "mock-search", "target_search": "mock-perception"}


def stamp(seconds: float) -> Stamp:
    return Stamp(seconds, CLOCK)


def header(frame_id: str, seconds: int) -> dict:
    return {"frame_id": frame_id, "stamp": {"sec": seconds, "nanosec": 0}}


def odometry(namespace: str, sequence: int, seconds: int, x: float, y: float):
    message = {
        "type": "nav_msgs/msg/Odometry",
        "header": header(f"{namespace}/odom", seconds),
        "child_frame_id": f"{namespace}/base_link",
        "pose": {"pose": {"position": {"x": x, "y": y, "z": 1.5},
                          "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0}},
                 "covariance": [0.0] * 36},
    }
    return pose_reading_from_odometry(message, namespace, "kiss_icp", CLOCK, sequence)


def drone2_transform(seconds: float) -> FrameTransform:
    # map <- drone2/odom, as the SLAM backend would broadcast it (drone2 starts 20 m along x).
    return FrameTransform("map", "drone2/odom", Point3(20.0, 0.0, 0.0),
                          (0.0, 0.0, sqrt(0.5), sqrt(0.5)), stamp(seconds), "slam_backend")


def cloud(sequence: int, seconds: int, revision: int):
    message = {"type": "sensor_msgs/msg/PointCloud2", "topic": "/map/cloud",
               "header": header("map", seconds), "width": 5000, "height": 1}
    # Mock: the backend does not publish a map revision yet; this fixture supplies one.
    return cloud_from_message(message, "slam_backend", CLOCK, sequence,
                              f"/map/cloud@{seconds}", revision)


def grid(sequence: int, seconds: int):
    message = {"type": "nav_msgs/msg/OccupancyGrid", "topic": "/projected_map",
               "header": header("map", seconds),
               "info": {"resolution": 0.1, "width": 200, "height": 150,
                        "origin": {"position": {"x": -10.0, "y": -7.5, "z": 0.0},
                                   "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0}}}}
    return grid_from_message(message, "octomap_server", CLOCK, sequence,
                             f"/projected_map@{seconds}")


def activity(kind: str, sequence: int, seconds: float, fraction=None, viewpoints=()):
    return ActivityReport(kind, ROOM, OWNERS[kind], sequence, stamp(seconds), 1,
                          f"mock-{kind}", fraction, viewpoints)


def starting_view() -> SharedMapView:
    """Fleet profile, input owners and fixture rooms from a generated layout."""
    rectangles, _walls = generate_layout(LAYOUT_SEED, Settings())
    origin = Provenance(f"generate_world:seed-{LAYOUT_SEED}", stamp(0), 1,
                        EvidenceOrigin.EVALUATION_ONLY)
    # Assumption for this mock: the generated layout lines up with the SLAM map frame.
    rooms = rooms_from_layout(rectangles, f"seed-{LAYOUT_SEED}", origin, "map")
    return add_rooms(SharedMapView("ros_slam", dict(OWNERS)), rooms)


def example_items() -> list:
    return [
        (odometry("drone2", 1, 10, 1.0, 0.0), drone2_transform(10)),
        (odometry("drone1", 1, 11, 0.5, 0.5), None),  # No transform yet.
        cloud(1, 10, revision=1),
        grid(1, 10),
        activity("survey", 1, 12, fraction=0.9),
        activity("inspection", 1, 14, viewpoints=(f"{ROOM}:vp-1",)),
        (odometry("drone2", 3, 16, 2.0, 0.0), drone2_transform(16)),
        (odometry("drone2", 2, 13, 1.5, 0.0), drone2_transform(13)),  # Arrives late.
        cloud(2, 18, revision=2),  # Corrected map after a loop closure.
        (odometry("drone4", 1, 18, 0.0, 0.0), None),  # Not in the ros_slam profile.
    ]


def run_example() -> tuple[SharedMapView, tuple[str, ...]]:
    return replay(starting_view(), example_items())


def _coverage_text(coverage) -> str:
    if coverage is None:
        return "none"
    fraction = "not measured" if coverage.fraction is None else f"{coverage.fraction:.0%}"
    review = " [needs review]" if coverage.unresolved_region_ids else ""
    views = f", viewpoints {list(coverage.inspected_viewpoint_ids)}" if coverage.inspected_viewpoint_ids else ""
    return f"{fraction}{views} from {coverage.provenance.producer}{review}"


def summary(view: SharedMapView) -> list[str]:
    lines = ["UAV poses:"]
    for uav_id, result in sorted(view.poses.items()):
        pose, reading = result.shared_pose, result.reading
        if pose is None:
            lines.append(f"  {uav_id}: unavailable ({result.reason})")
        else:
            p = pose.position
            lines.append(f"  {uav_id}: ({p.x:.2f}, {p.y:.2f}, {p.z:.2f}) in {pose.frame_id}, "
                         f"acquired {reading.acquired_at.seconds} s, sequence {reading.sequence}")
    lines.append("Map layers:")
    for kind, layer in sorted(view.layers.items()):
        source = layer.update.source
        lines.append(f"  {kind}: {source.topic} in {source.frame_id}, local update "
                     f"{layer.local_update}, upstream revision {source.upstream_revision}")
    room = view.rooms[ROOM]
    lines.append(f"Rooms: {len(view.rooms)} from the generated layout "
                 f"(origin {room.geometry_provenance.origin.value})")
    lines.append(f"  {ROOM} survey: {_coverage_text(room.mapping_coverage)}")
    lines.append(f"  {ROOM} inspection: {_coverage_text(room.visual_coverage)}")
    lines.append(f"  {ROOM} target search: {_coverage_text(room.target_search_coverage)}")
    return lines


def main() -> int:
    view, log = run_example()
    print("Mock replay (no ROS):")
    for number, line in enumerate(log, start=1):
        print(f"  {number:2}. {line}")
    for line in summary(view):
        print(line)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
