"""Checks for multi-agent collaboration, grouped by requirement. Every input is a mock."""
import unittest
from dataclasses import replace

from collaboration import Collaboration, CollaborationError, Sighting
from coordination_kernel import FactKind, MapRef, MotionLimits, Phase
from mission_models import (
    AltitudeBand, Capability, EvidenceOrigin, ExecutionState, HealthStatus, Observation, Point3,
    PoseEstimate, Provenance, Stamp, TaskStatus, UAV,
)
from role_assignment import RoleAssigner, RoleRules
from task_assignment import LAB_ROUTINES, RouteResult, TaskScheduler

RUN = "collab-test"
CLOCK = f"simulation:{RUN}"
MAP = MapRef("test-map", 1, "map")
LIMITS = MotionLimits(0.6, AltitudeBand(0.5, 1.5, "map"), 0.4)  # Mock limits.
PLANNER = "mock-route-planner"
PERCEPTION = "mock-perception"
EVIDENCE = {FactKind.VIEWS_DONE: PERCEPTION, FactKind.TARGET_VERIFIED: PERCEPTION,
            FactKind.FRONTIER_DONE: "mock-mapping"}
INSPECTION = frozenset({Capability.WAYPOINT_FLIGHT, Capability.RGB_INSPECTION,
                        Capability.TARGET_DETECTION})
FLEET = ("uav-1", "uav-2", "uav-3")


def at(seconds):
    return Stamp(seconds, CLOCK)


def make_uav(uav_id, seen, capabilities=INSPECTION, health=HealthStatus.OPERATIONAL):
    pose = PoseEstimate(Point3(0.0, 0.0, 1.0), (0.0, 0.0, 0.0, 1.0), "map",
                        Provenance("mock-localiser", at(seen), 1))
    return UAV(uav_id, frozenset(capabilities), health, ExecutionState.IDLE,
               Provenance(f"mock-{uav_id}-status", at(seen), 1), pose_estimate=pose)


def fleet(seen, **changes):
    """All three UAVs, idle and healthy. `changes` maps a UAV ID to a replace() dict."""
    return [replace(make_uav(uav_id, seen), **changes.get(uav_id, {})) for uav_id in FLEET]


def route(task_id, uav_id, cost, computed):
    return RouteResult(task_id, uav_id, cost is not None, cost, MAP, at(computed), PLANNER)


def observation(obs_id, source, captured, ref=None, origin=EvidenceOrigin.OPERATIONAL, clock=CLOCK):
    return Observation(obs_id, "target_candidate", source,
                       Provenance(PERCEPTION, Stamp(captured, clock), 1, origin),
                       f"{source}/camera", "mock-detection-v1", ref or f"mock-image:{obs_id}")


def sighting(obs_id="obs-1", source="uav-1", captured=4.0, candidate="target-1", **kwargs):
    return Sighting(candidate, observation(obs_id, source, captured, **kwargs), "alcove-door",
                    "alcove-far-side")


def make_collaboration(assigner_rules=None):
    scheduler = TaskScheduler(RUN, MAP, LAB_ROUTINES, LIMITS, PLANNER, EVIDENCE)
    assigner = RoleAssigner(scheduler, assigner_rules) if assigner_rules else None
    return Collaboration(scheduler, FLEET, assigner)


def verify_routes(computed, costs=None):
    costs = costs or {"uav-1": 1.0, "uav-2": 2.0, "uav-3": 3.0}
    return [route("verify-target-1", uav_id, cost, computed) for uav_id, cost in costs.items()]


def events(collab, name):
    return [event for event in collab.scheduler.events if event["event"] == name]


class SharedSightingTests(unittest.TestCase):
    """COLLAB-R1: identity is kept and duplicates have one mission effect."""

    def test_sighting_keeps_source_times_and_evidence(self):
        collab = make_collaboration()
        self.assertEqual(collab.receive_sighting(sighting(), 5.0), "reported")
        event = events(collab, "sighting_reported")[0]
        self.assertEqual((event["source"], event["observation"], event["candidate"]),
                         ("uav-1", "obs-1", "target-1"))
        self.assertEqual((event["captured_at"], event["received_at"]), (4.0, 5.0))
        self.assertEqual(event["evidence"], "mock-image:obs-1")
        finding = collab.candidates["target-1"].findings[0]
        self.assertEqual(finding.received_at, at(5.0))
        self.assertEqual(finding.sighting.observation.provenance.observed_at, at(4.0))

    def test_repeat_delivery_creates_one_task(self):
        collab = make_collaboration()
        collab.receive_sighting(sighting(), 5.0)
        self.assertEqual(collab.receive_sighting(sighting(), 6.0), "ignored: duplicate")
        self.assertEqual(list(collab.scheduler.tasks), ["verify-target-1"])
        self.assertEqual(len(events(collab, "verification_requested")), 1)
        self.assertEqual(len(collab.candidates["target-1"].findings), 1)

    def test_second_report_of_same_candidate_is_merged(self):
        collab = make_collaboration()
        collab.receive_sighting(sighting(), 5.0)
        self.assertEqual(collab.receive_sighting(sighting("obs-2", captured=5.5), 6.0), "merged")
        self.assertEqual(list(collab.scheduler.tasks), ["verify-target-1"])
        self.assertEqual(len(collab.candidates["target-1"].findings), 2)

    def test_reused_observation_id_with_other_content_is_refused(self):
        collab = make_collaboration()
        collab.receive_sighting(sighting(), 5.0)
        result = collab.receive_sighting(sighting(captured=4.5), 6.0)
        self.assertTrue(result.startswith("refused: observation ID reused"))
        self.assertEqual(len(collab.candidates["target-1"].findings), 1)

    def test_bad_sightings_are_refused_without_a_task(self):
        cases = {
            "unknown source": sighting(source="uav-9"),
            "evaluation-only": sighting(origin=EvidenceOrigin.EVALUATION_ONLY),
            "other clock": sighting(clock="simulation:other-run"),
            "future time": sighting(captured=9.0),
        }
        for name, bad in cases.items():
            with self.subTest(name):
                collab = make_collaboration()
                self.assertTrue(collab.receive_sighting(bad, 5.0).startswith("refused"))
                self.assertEqual(collab.scheduler.tasks, {})

    def test_sighting_needs_a_different_second_viewpoint(self):
        with self.assertRaises(CollaborationError):
            Sighting("target-1", observation("obs-1", "uav-1", 4.0), "alcove-door", "alcove-door")


class TeammateChoiceTests(unittest.TestCase):
    """COLLAB-R2: one task, a different capable UAV, or the work stays pending."""

    def test_reporter_is_not_chosen_even_when_nearest(self):
        collab = make_collaboration()
        collab.receive_sighting(sighting(), 5.0)
        attempts = collab.schedule(fleet(6.0), verify_routes(6.0), (), 6.0)
        self.assertEqual(attempts, ["verify-target-1/attempt-1"])
        decision = events(collab, "allocation_decision")[0]
        self.assertEqual(decision["uav"], "uav-2")
        self.assertEqual(decision["not_eligible"]["uav-1"], "reporter cannot verify its own sighting")

    def test_no_eligible_teammate_leaves_verification_pending(self):
        collab = make_collaboration()
        collab.receive_sighting(sighting(), 5.0)
        uavs = fleet(6.0, **{"uav-2": {"capabilities": frozenset({Capability.WAYPOINT_FLIGHT})}})
        routes = verify_routes(6.0, {"uav-1": 1.0, "uav-2": 2.0, "uav-3": None})
        self.assertEqual(collab.schedule(uavs, routes, (), 6.0), [])
        self.assertEqual(collab.scheduler.tasks["verify-target-1"].task.status, TaskStatus.BLOCKED)
        candidate = collab.candidates["target-1"]
        self.assertEqual(candidate.status, "pending")
        self.assertIn("no eligible UAV", candidate.reason)
        waiting = events(collab, "verification_waiting")[0]
        self.assertEqual(waiting["candidate"], "target-1")
        self.assertFalse(any(e.get("uav") == "uav-1" for e in events(collab, "assignment_proposed")))

    def test_reporter_exclusion_also_applies_through_the_role_assigner(self):
        collab = make_collaboration(RoleRules("dynamic"))
        collab.receive_sighting(sighting(), 5.0)
        attempts = collab.schedule(fleet(6.0), verify_routes(6.0), (), 6.0)
        self.assertEqual(len(attempts), 1)
        owner = collab.scheduler.active_attempt(task_id="verify-target-1")
        self.assertEqual(owner.proposal.key.uav, "uav-2")
        self.assertEqual(owner.phase, Phase.PROPOSED)
        self.assertEqual(events(collab, "role_requested")[0]["uav"], "uav-2")


if __name__ == "__main__":
    unittest.main()
