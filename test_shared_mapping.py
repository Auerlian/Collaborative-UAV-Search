"""Focused checks for shared_mapping.py. Plain recorded-shaped fixtures, no ROS.

Run from the repository root: python3 -m unittest test_shared_mapping -v
"""
import unittest
from dataclasses import replace
from math import sqrt

from mission_models import (
    EvidenceOrigin, Mission, MissionStatus, Point3, Provenance, Region, Room, Stamp, WorldState,
)
from shared_mapping import (
    ActivityReport, CloudUpdate, FrameTransform, GridUpdate, MappingError, PoseReading,
    SharedMapView, accept_pose, add_rooms, apply_map_update, cloud_from_message,
    grid_from_message, grid_snapshot, normalise_uav_id, pose_reading_from_odometry,
    record_activity, replay, rooms_from_layout, update_pose,
)
import mapping_example
from generate_world import Rect

CLOCK = "simulation:run-1"
YAW_90 = (0.0, 0.0, sqrt(0.5), sqrt(0.5))
LEVEL = (0.0, 0.0, 0.0, 1.0)


def stamp(seconds, clock=CLOCK):
    return Stamp(seconds, clock)


def reading(namespace="drone2", sequence=1, seconds=10.0, frame="drone2/odom",
            position=(1.0, 0.0, 1.5), covariance=None, **changes):
    values = dict(namespace=namespace, producer="kiss_icp", sequence=sequence,
                  acquired_at=stamp(seconds), frame_id=frame, position=Point3(*position),
                  quaternion_xyzw=LEVEL, covariance=covariance)
    values.update(changes)
    return PoseReading(**values)


def transform(seconds=10.0, child="drone2/odom", clock=CLOCK, parent="map"):
    # map <- drone2/odom: drone2 started 20 m along x, turned 90 degrees.
    return FrameTransform(parent, child, Point3(20.0, 0.0, 0.0), YAW_90, stamp(seconds, clock),
                          "slam_backend")


def odometry_message(sec=10, covariance=None):
    return {
        "type": "nav_msgs/msg/Odometry",
        "header": {"frame_id": "drone2/odom", "stamp": {"sec": sec, "nanosec": 500000000}},
        "child_frame_id": "drone2/base_link",
        "pose": {"pose": {"position": {"x": 1.0, "y": 2.0, "z": 1.5},
                          "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0}},
                 "covariance": covariance or [0.0] * 36},
    }


def cloud_message(sec=10, frame="map"):
    return {"type": "sensor_msgs/msg/PointCloud2", "topic": "/map/cloud",
            "header": {"frame_id": frame, "stamp": {"sec": sec, "nanosec": 0}},
            "width": 5000, "height": 1}


def grid_message(sec=10, frame="map"):
    return {"type": "nav_msgs/msg/OccupancyGrid", "topic": "/projected_map",
            "header": {"frame_id": frame, "stamp": {"sec": sec, "nanosec": 0}},
            "info": {"resolution": 0.1, "width": 200, "height": 150,
                     "origin": {"position": {"x": -10.0, "y": -7.5, "z": 0.0},
                                "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0}}}}


def cloud(sequence=1, sec=10, revision=None, frame="map", producer="slam_backend"):
    return cloud_from_message(cloud_message(sec, frame), producer, CLOCK, sequence,
                              f"/map/cloud@{sec}", revision)


def grid(sequence=1, sec=10, revision=None, producer="octomap_server"):
    return grid_from_message(grid_message(sec), producer, CLOCK, sequence,
                             f"/projected_map@{sec}", revision)


OWNERS = {"pose": "kiss_icp", "cloud": "slam_backend", "grid": "octomap_server",
          "survey": "mock-search", "inspection": "mock-search", "target_search": "mock-perception"}


def room(room_id="room-a", frame="map"):
    region = Region(f"{room_id}:region", frame, ((0.0, 0.0), (4.0, 0.0), (4.0, 3.0), (0.0, 3.0)),
                    0.0, 2.5, 1)
    return Room(room_id, region, Provenance("fixture-layout", stamp(0), 1,
                                            EvidenceOrigin.EVALUATION_ONLY))


def view_with_room():
    return add_rooms(SharedMapView("ros_slam", dict(OWNERS)), (room(),))


def activity(kind="survey", sequence=1, seconds=12.0, producer=None, viewpoints=(),
             fraction=None, geometry_revision=1, room_id="room-a"):
    producer = producer or OWNERS[kind]
    return ActivityReport(kind, room_id, producer, sequence, stamp(seconds), geometry_revision,
                          f"mock-{kind}", fraction, viewpoints)


class FleetPoseTests(unittest.TestCase):
    """MAP-R1 and MAP-R2."""

    def test_each_profile_has_its_own_names(self):
        self.assertEqual(normalise_uav_id("ros_slam", "drone2"), "uav-2")
        self.assertEqual(normalise_uav_id("root_sim", "drone_1"), "uav-2")
        for profile, name in (("ros_slam", "drone_1"), ("root_sim", "drone2"),
                              ("ros_slam", "drone4"), ("ros_slam", "/drone2"),
                              ("ros_slam", "uav-2"), ("gazebo", "drone2")):
            with self.subTest(profile=profile, name=name):
                with self.assertRaises(MappingError):
                    normalise_uav_id(profile, name)

    def test_unknown_uav_pose_is_rejected(self):
        with self.assertRaises(MappingError):
            accept_pose("ros_slam", reading(namespace="drone4", frame="drone4/odom"))

    def test_valid_transform_places_pose_in_map(self):
        covariance = tuple(float(i == j) * (i + 1) for i in range(6) for j in range(6))
        result = accept_pose("ros_slam", reading(covariance=covariance), transform())
        pose = result.shared_pose
        self.assertEqual(result.uav_id, "uav-2")
        self.assertEqual(pose.frame_id, "map")
        self.assertAlmostEqual(pose.position.x, 20.0)
        self.assertAlmostEqual(pose.position.y, 1.0)
        self.assertAlmostEqual(pose.position.z, 1.5)
        for got, want in zip(pose.quaternion_xyzw, YAW_90):
            self.assertAlmostEqual(got, want)
        # Source, acquisition time and sequence come from the reading.
        self.assertEqual(pose.provenance.producer, "kiss_icp")
        self.assertEqual(pose.provenance.observed_at, stamp(10.0))
        self.assertEqual(pose.provenance.revision, 1)
        # A 90 degree yaw swaps the x and y variances.
        self.assertAlmostEqual(pose.covariance[0], 2.0)
        self.assertAlmostEqual(pose.covariance[7], 1.0)
        self.assertAlmostEqual(pose.covariance[14], 3.0)

    def test_extreme_quaternion_scales_do_not_break_replay(self):
        for scale in (1e-200, 1e308):
            with self.subTest(scale=scale):
                pose = reading(quaternion_xyzw=(0.0, 0.0, 0.0, scale))
                yaw = replace(transform(), quaternion_xyzw=(0.0, 0.0, scale, scale))
                view, log = replay(view_with_room(), [(pose, yaw)])
                self.assertTrue(log[0].startswith("applied:"))
                result = view.poses["uav-2"].shared_pose
                self.assertAlmostEqual(result.position.y, 1.0)
                for got, expected in zip(result.quaternion_xyzw, YAW_90):
                    self.assertAlmostEqual(got, expected)

    def test_pose_already_in_map_needs_no_transform(self):
        result = accept_pose("ros_slam", reading(frame="map"))
        self.assertEqual(result.shared_pose.position, Point3(1.0, 0.0, 1.5))
        self.assertIsNone(result.shared_pose.covariance)

    def test_missing_or_unusable_transform_leaves_pose_unavailable(self):
        cases = {
            "missing": None,
            "other child": transform(child="drone1/odom"),
            "other parent": transform(parent="world"),
            "other clock": transform(clock="simulation:run-2"),
            "too far in time": transform(seconds=11.0),
        }
        for name, candidate in cases.items():
            with self.subTest(name):
                result = accept_pose("ros_slam", reading(), candidate)
                self.assertIsNone(result.shared_pose)
                self.assertIn("unavailable", result.reason)

    def test_simulator_truth_is_not_an_estimate(self):
        with self.assertRaises(MappingError):
            accept_pose("ros_slam", reading(origin=EvidenceOrigin.EVALUATION_ONLY), transform())

    def test_pose_needs_time_frame_and_source(self):
        for changes in ({"acquired_at": 10.0}, {"frame_id": ""}, {"producer": ""},
                        {"sequence": 0}, {"quaternion_xyzw": (0.0, 0.0, 0.0, 0.0)}):
            with self.subTest(changes=changes):
                with self.assertRaises(ValueError):
                    reading(**changes)

    def test_odometry_message_keeps_header_time_and_frame(self):
        result = pose_reading_from_odometry(odometry_message(), "drone2", "kiss_icp", CLOCK, 4)
        self.assertEqual(result.acquired_at, stamp(10.5))
        self.assertEqual(result.frame_id, "drone2/odom")
        self.assertEqual(result.sequence, 4)
        self.assertIsNone(result.covariance)  # All zeros means not reported, not zero error.
        with self.assertRaises(MappingError):
            pose_reading_from_odometry({"type": "geometry_msgs/msg/PoseStamped"}, "drone2",
                                       "kiss_icp", CLOCK, 1)

    def test_odometry_rejects_wrong_or_missing_child_frame(self):
        for frame in ("drone3/base_link", "drone20/base_link", "", None):
            with self.subTest(frame=frame):
                message = odometry_message()
                if frame is None:
                    del message["child_frame_id"]
                else:
                    message["child_frame_id"] = frame
                with self.assertRaisesRegex(MappingError, "child.frame"):
                    pose_reading_from_odometry(message, "drone2", "kiss_icp", CLOCK, 1)


class MapInputTests(unittest.TestCase):
    """MAP-R3 and the revision part of MAP-R6."""

    def test_cloud_and_grid_keep_their_own_representation(self):
        point_cloud, occupancy = cloud(), grid()
        self.assertIsInstance(point_cloud, CloudUpdate)
        self.assertIsInstance(occupancy, GridUpdate)
        self.assertEqual(point_cloud.point_count, 5000)
        self.assertFalse(hasattr(point_cloud, "width_cells"))  # No invented grid size.
        self.assertEqual((occupancy.width_cells, occupancy.height_cells), (200, 150))
        self.assertEqual(occupancy.resolution_m, 0.1)
        for update, topic, producer in ((point_cloud, "/map/cloud", "slam_backend"),
                                        (occupancy, "/projected_map", "octomap_server")):
            self.assertEqual(update.source.topic, topic)
            self.assertEqual(update.source.producer, producer)
            self.assertEqual(update.source.frame_id, "map")
            self.assertEqual(update.source.acquired_at, stamp(10))

    def test_each_reader_refuses_the_other_type(self):
        with self.assertRaises(MappingError):
            cloud_from_message(grid_message(), "slam_backend", CLOCK, 1, "ref")
        with self.assertRaises(MappingError):
            grid_from_message(cloud_message(), "octomap_server", CLOCK, 1, "ref")

    def test_shared_grid_record_needs_a_real_upstream_revision(self):
        self.assertIsNone(cloud().source.upstream_revision)
        self.assertIsNone(grid_snapshot(grid(sequence=3)))
        snapshot = grid_snapshot(grid(sequence=3, revision=7))
        self.assertEqual(snapshot.provenance.revision, 7)
        self.assertEqual((snapshot.width_cells, snapshot.height_cells), (200, 150))
        self.assertEqual(snapshot.data_ref, "/projected_map@10")


class OrderedUpdateTests(unittest.TestCase):
    """MAP-R4 and MAP-R5."""

    def test_duplicate_and_older_poses_keep_the_newer_pose(self):
        view = view_with_room()
        view = update_pose(view, reading(sequence=2, seconds=12.0), transform(12.0)).view
        newer = view.poses["uav-2"]
        for name, late in (("duplicate", reading(sequence=2, seconds=12.0)),
                           ("older sequence", reading(sequence=1, seconds=10.0)),
                           ("reused sequence", reading(sequence=2, seconds=13.0)),
                           ("time went back", reading(sequence=3, seconds=11.0)),
                           ("other clock", reading(sequence=3, acquired_at=stamp(20, "sim:run-2")))):
            with self.subTest(name):
                result = update_pose(view, late, transform(late.acquired_at.seconds))
                self.assertFalse(result.applied)
                self.assertIs(result.view, view)
                self.assertEqual(result.view.poses["uav-2"], newer)

    def test_newer_pose_without_transform_is_kept_as_unavailable(self):
        view = update_pose(view_with_room(), reading(sequence=1), transform()).view
        result = update_pose(view, reading(sequence=2, seconds=11.0))
        self.assertTrue(result.applied)
        self.assertIsNone(result.view.poses["uav-2"].shared_pose)
        self.assertEqual(result.view.poses["uav-2"].reading.sequence, 2)

    def test_only_the_owner_can_update(self):
        view = view_with_room()
        cases = ((update_pose, reading(producer="ground_truth_bridge")),
                 (apply_map_update, cloud(producer="someone_else")),
                 (record_activity, activity("inspection", producer="mock-perception")))
        for function, update in cases:
            with self.subTest(function.__name__):
                result = function(view, update)
                self.assertFalse(result.applied)
                self.assertIn("does not own", result.reason)

    def test_map_update_leaves_other_layer_poses_and_coverage(self):
        view = update_pose(view_with_room(), reading(), transform()).view
        view = apply_map_update(view, grid()).view
        view = record_activity(view, activity("survey")).view
        before = view
        view = apply_map_update(view, cloud(sequence=1)).view
        view = apply_map_update(view, cloud(sequence=2, sec=12)).view
        self.assertEqual(view.layers["cloud"].local_update, 2)
        self.assertEqual(view.layers["grid"], before.layers["grid"])
        self.assertEqual(view.poses, before.poses)
        self.assertEqual(view.rooms, before.rooms)
        stale = apply_map_update(view, cloud(sequence=1))
        self.assertFalse(stale.applied)
        self.assertEqual(stale.view.layers["cloud"].update.source.sequence, 2)

    def test_survey_alone_does_not_imply_inspection(self):
        view = record_activity(view_with_room(), activity("survey", fraction=0.8)).view
        surveyed = view.rooms["room-a"]
        self.assertEqual(surveyed.mapping_coverage.fraction, 0.8)
        self.assertIsNone(surveyed.visual_coverage)
        self.assertIsNone(surveyed.target_search_coverage)
        view = record_activity(view, activity("inspection", seconds=14.0, viewpoints=("vp-1",))).view
        inspected = view.rooms["room-a"]
        self.assertEqual(inspected.mapping_coverage, surveyed.mapping_coverage)
        self.assertEqual(inspected.visual_coverage.inspected_viewpoint_ids, ("vp-1",))
        self.assertIsNone(inspected.visual_coverage.fraction)  # One viewpoint is not "fully searched".
        self.assertIsNone(inspected.target_search_coverage)
        view = record_activity(view, activity("target_search", seconds=15.0)).view
        self.assertEqual(view.rooms["room-a"].visual_coverage, inspected.visual_coverage)
        self.assertEqual(view.rooms["room-a"].target_search_coverage.provenance.producer,
                         "mock-perception")

    def test_older_activity_does_not_replace_newer(self):
        view = record_activity(view_with_room(), activity("inspection", sequence=2, seconds=14.0,
                                                          viewpoints=("vp-1", "vp-2"))).view
        late = record_activity(view, activity("inspection", sequence=1, seconds=13.0,
                                              viewpoints=("vp-1",)))
        self.assertFalse(late.applied)
        self.assertEqual(late.view.rooms["room-a"].visual_coverage.inspected_viewpoint_ids,
                         ("vp-1", "vp-2"))


class MapRevisionTests(unittest.TestCase):
    """MAP-R6 and MAP-R7."""

    def surveyed_view(self, first_cloud):
        view = apply_map_update(view_with_room(), first_cloud).view
        view = record_activity(view, activity("survey", fraction=1.0)).view
        return record_activity(view, activity("inspection", seconds=14.0, viewpoints=("vp-1",))).view

    def test_corrected_map_keeps_evidence_but_marks_it_for_review(self):
        view = self.surveyed_view(cloud(sequence=1, revision=1))
        before = view.rooms["room-a"]
        result = apply_map_update(view, cloud(sequence=2, sec=18, revision=2))
        self.assertTrue(result.applied)
        self.assertIn("room-a", result.reason)
        after = result.view.rooms["room-a"]
        for name in ("mapping_coverage", "visual_coverage"):
            old, new = getattr(before, name), getattr(after, name)
            self.assertEqual(new.fraction, old.fraction)
            self.assertEqual(new.inspected_viewpoint_ids, old.inspected_viewpoint_ids)
            self.assertEqual(new.unresolved_region_ids, ("room-a:region",))
        self.assertIsNone(after.target_search_coverage)
        self.assertEqual(set(result.view.rooms), {"room-a"})  # Nothing moved to another room.

    def test_late_evidence_from_before_the_change_needs_review(self):
        view = self.surveyed_view(cloud(sequence=1, revision=1))
        view = apply_map_update(view, cloud(sequence=2, sec=18, revision=2)).view
        late = record_activity(view, activity("target_search", seconds=16.0))
        self.assertIn("needs review", late.reason)
        self.assertEqual(late.view.rooms["room-a"].target_search_coverage.unresolved_region_ids,
                         ("room-a:region",))
        fresh = record_activity(view, activity("survey", sequence=2, seconds=19.0, fraction=0.5))
        self.assertEqual(fresh.view.rooms["room-a"].mapping_coverage.unresolved_region_ids, ())
        wrong_geometry = record_activity(view, activity("target_search", seconds=19.0,
                                                        geometry_revision=2))
        self.assertIn("geometry revision", wrong_geometry.reason)

    def test_late_grid_correction_does_not_lower_review_cutoff(self):
        view = self.surveyed_view(cloud(revision=1))
        view = apply_map_update(view, grid(revision=1)).view
        view = apply_map_update(view, cloud(sequence=2, sec=30, revision=2)).view
        late_grid = apply_map_update(view, grid(sequence=2, sec=20, revision=2))
        self.assertTrue(late_grid.applied)
        self.assertEqual(late_grid.view.geometry_changes["map"], stamp(30))

        late_report = record_activity(late_grid.view, activity(sequence=2, seconds=25))
        coverage = late_report.view.rooms["room-a"].mapping_coverage
        self.assertEqual(coverage.unresolved_region_ids, ("room-a:region",))

    def test_grid_metadata_can_trigger_review_without_a_revision(self):
        first = grid()
        view = apply_map_update(view_with_room(), first).view
        view = record_activity(view, activity(fraction=0.5)).view
        same_geometry = grid(sequence=2, sec=15)
        unchanged = apply_map_update(view, same_geometry).view
        self.assertFalse(unchanged.rooms["room-a"].mapping_coverage.unresolved_region_ids)
        changes = (
            {"resolution_m": 0.2},
            {"width_cells": 300},
            {"height_cells": 300},
            {"origin": replace(same_geometry.origin, position=Point3(1, 0, 0))},
            {"origin": replace(same_geometry.origin, quaternion_xyzw=YAW_90)},
        )
        for fields in changes:
            with self.subTest(fields=fields):
                changed = apply_map_update(view, replace(same_geometry, **fields))
                coverage = changed.view.rooms["room-a"].mapping_coverage
                self.assertIn("grid geometry changed", changed.reason)
                self.assertEqual(coverage.fraction, 0.5)
                self.assertEqual(coverage.unresolved_region_ids, ("room-a:region",))

    def test_frame_change_marks_rooms_in_that_frame(self):
        view = self.surveyed_view(cloud(sequence=1))
        moved = apply_map_update(view, cloud(sequence=2, sec=18, frame="world")).view
        self.assertEqual(moved.rooms["room-a"].mapping_coverage.unresolved_region_ids,
                         ("room-a:region",))

    def test_local_update_count_is_not_an_upstream_revision(self):
        view = self.surveyed_view(cloud(sequence=1))
        view = apply_map_update(view, cloud(sequence=2, sec=18)).view
        layer = view.layers["cloud"]
        self.assertEqual(layer.local_update, 2)
        self.assertIsNone(layer.update.source.upstream_revision)
        # Known limit: with no upstream revision a correction cannot be detected.
        self.assertEqual(view.rooms["room-a"].mapping_coverage.unresolved_region_ids, ())

    def test_no_room_source_means_no_rooms(self):
        view = SharedMapView("ros_slam", dict(OWNERS))
        view = apply_map_update(view, cloud()).view
        view = apply_map_update(view, grid()).view
        result = record_activity(view, activity("survey"))
        self.assertFalse(result.applied)
        self.assertEqual(result.view.rooms, {})

    def test_layout_rooms_keep_their_evaluation_only_origin(self):
        rects = [Rect(-10.0, -7.5, 5.0, 4.5), Rect(-5.0, -7.5, 2.0, 15.0, corridor=True)]
        origin = Provenance("generate_world:seed-7", stamp(0), 1, EvidenceOrigin.EVALUATION_ONLY)
        rooms = rooms_from_layout(rects, "seed-7", origin, "map")
        self.assertEqual([r.id for r in rooms], ["seed-7:room-0", "seed-7:room-1"])
        self.assertEqual(rooms[0].region.boundary_xy,
                         ((-10.0, -7.5), (-5.0, -7.5), (-5.0, -3.0), (-10.0, -3.0)))
        self.assertTrue(all(r.geometry_provenance.origin == EvidenceOrigin.EVALUATION_ONLY
                            for r in rooms))
        with self.assertRaises(MappingError):
            rooms_from_layout(rects, "seed-7", Provenance("generate_world", stamp(0), 1), "map")

    def test_operational_state_rejects_evaluation_only_room_geometry(self):
        mission = Mission("run-1", "Search", MissionStatus.RUNNING, stamp(0), ())
        view = record_activity(view_with_room(), activity(fraction=1.0)).view
        fixture_room = view.rooms["room-a"]
        self.assertEqual(fixture_room.mapping_coverage.fraction, 1.0)  # Replay can show it.
        with self.assertRaisesRegex(ValueError, "Evaluation-only evidence"):
            WorldState(1, stamp(12), mission, rooms=(fixture_room,))

        live_room = replace(fixture_room, geometry_provenance=Provenance("mapping", stamp(0), 1))
        state = WorldState(1, stamp(12), mission, rooms=(live_room,))
        self.assertEqual(state.rooms, (live_room,))

    def test_replay_gives_the_same_final_state(self):
        items = mapping_example.example_items()
        first, log = replay(mapping_example.starting_view(), items)
        again, again_log = replay(mapping_example.starting_view(), items)
        self.assertEqual(first, again)
        self.assertEqual(log, again_log)
        # Delivering every item twice changes nothing: repeats are ignored.
        doubled, _ = replay(mapping_example.starting_view(), [i for i in items for _ in (1, 2)])
        self.assertEqual(doubled, first)
        room_record = first.rooms[mapping_example.ROOM]
        self.assertEqual(room_record.geometry_provenance.origin, EvidenceOrigin.EVALUATION_ONLY)
        self.assertEqual(first.poses["uav-2"].reading.sequence, 3)
        self.assertIsNone(first.poses["uav-1"].shared_pose)
        self.assertEqual(room_record.visual_coverage.unresolved_region_ids,
                         (f"{mapping_example.ROOM}:region",))
        self.assertTrue(log[-1].startswith("rejected: Unknown UAV namespace 'drone4'"))


if __name__ == "__main__":
    unittest.main()
