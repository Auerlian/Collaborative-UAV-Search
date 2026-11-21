"""Tests for the production composition boundary; inputs are typed records."""
import unittest

from collaboration import Ack, Message, MessageKind
from coordination_kernel import FactKind, MapRef, MotionLimits
from fleet_coordinator import FleetCoordinator
from mission_models import (
    AltitudeBand, Capability, CheckKind, Condition, ExecutionState, Goal,
    HealthStatus, Point3, PoseEstimate, Provenance, RoleKind, Stamp, Task,
    TaskKind, UAV,
)
from role_assignment import RoleRules
from task_assignment import LAB_ROUTINES, RouteResult, TaskScheduler


RUN = "generated-three-drone"
CLOCK = f"simulation:{RUN}"
MAP = MapRef("generated-world-sha", 1, "map")
FLEET = ("drone1", "drone2", "drone3")
INSPECTION = frozenset({Capability.WAYPOINT_FLIGHT, Capability.RGB_INSPECTION,
                        Capability.TARGET_DETECTION})


def stamp(seconds):
    return Stamp(seconds, CLOCK)


def make_scheduler():
    hard = MotionLimits(.3, AltitudeBand(.5, 1.3, "map"), .48)
    return TaskScheduler(
        RUN, MAP, LAB_ROUTINES, hard, "generated-route-adapter",
        {FactKind.VIEWS_DONE: "generated-room-search",
         FactKind.TARGET_VERIFIED: "chameleon-detector"},
        coordinator_epoch="generated-coordinator", executor_boot="px4-sitl")


def room_task():
    return Task(
        id="search-room-2", kind=TaskKind.SEARCH_ROOM,
        goal=Goal(region_id="room-2", viewpoint_ids=("room-2-view-1",)),
        priority=1, required_capabilities=INSPECTION, preconditions=(),
        ongoing_guards=(), completion_criteria=(Condition(
            "room-2-views", CheckKind.VIEWPOINTS_INSPECTED, "search-room-2",
            required_ids=("room-2-view-1",)),),
        created=Provenance("generated-map-adapter", stamp(0), 1), max_attempts=2)


def uav(uav_id, seconds=1):
    pose = PoseEstimate(Point3(0, 0, 1), (0, 0, 0, 1), "map",
                        Provenance("slam-pose-adapter", stamp(seconds), 1))
    return UAV(uav_id, INSPECTION, HealthStatus.OPERATIONAL, ExecutionState.IDLE,
               Provenance("px4-status-adapter", stamp(seconds), 1),
               pose_estimate=pose)


def route(uav_id, seconds=1):
    return RouteResult("search-room-2", uav_id, True, float(FLEET.index(uav_id) + 1),
                       MAP, stamp(seconds), "generated-route-adapter",
                       region_ids=("room-2",))


class FleetCoordinatorTests(unittest.TestCase):
    def setUp(self):
        self.coordinator = FleetCoordinator(
            make_scheduler(), FLEET,
            RoleRules("fixed", {uav_id: RoleKind.FINDER for uav_id in FLEET}))
        self.coordinator.add_task(room_task(), 0)

    def ack_start(self, uav_id, sequence):
        ack = Ack(RUN, f"{RUN}/start", uav_id, stamp(.1))
        self.coordinator.send(Message(MessageKind.CONTROL, uav_id, sequence, ack), .1)
        self.coordinator.deliver(.1, budget=0)

    def test_start_acknowledgements_gate_assignments_and_choose_nearest_route(self):
        self.assertEqual("sent", self.coordinator.start(0))
        self.assertEqual([], self.coordinator.assign([uav(i) for i in FLEET],
                                                     [route(i) for i in FLEET], 1))
        for index, uav_id in enumerate(FLEET, 1):
            self.ack_start(uav_id, index)
        attempts = self.coordinator.assign([uav(i) for i in FLEET],
                                           [route(i) for i in FLEET], 1)
        self.assertEqual(["search-room-2/attempt-1"], attempts)
        execution = self.coordinator.scheduler.ledger[0]
        self.assertEqual("drone1", execution.proposal.key.uav)
        self.assertEqual("finder", execution.proposal.role.value)
        snapshot = self.coordinator.snapshot()
        self.assertEqual(list(FLEET), snapshot["fleet"])
        self.assertEqual("proposed", snapshot["assignments"][0]["phase"])

    def test_active_risk_keepout_is_merged_into_assignment_round(self):
        self.coordinator.start(0)
        for index, uav_id in enumerate(FLEET, 1):
            self.ack_start(uav_id, index)
        from risk_management import RiskReport
        result = self.coordinator.risks.open_restriction(
            RiskReport("blocked_doorway", "room-2", "slam-map", "cloud-revision-3",
                       stamp(.2), "route not observed clear"), .2)
        self.assertEqual("opened", result)
        attempts = self.coordinator.assign([uav(i) for i in FLEET],
                                           [route(i) for i in FLEET], 1)
        self.assertEqual([], attempts)
        refused = [event for event in self.coordinator.scheduler.events
                   if event["event"] == "task_deferred"]
        self.assertTrue(refused)
        self.assertIn("keep-out", str(refused[-1]["uavs"]))


if __name__ == "__main__":
    unittest.main()
