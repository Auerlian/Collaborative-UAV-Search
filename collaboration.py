"""Shared sightings and teammate verification on top of the task scheduler.

Local Python only. Sightings and second-view results are supplied by a
perception producer (mocks in the example and tests). The TaskScheduler still
picks which UAV gets the verification task; the optional RoleAssigner still
picks roles. This module creates the verification request, keeps the
reporter off it and checks the evidence that comes back. See COLLABORATION.md.
"""
from __future__ import annotations

from dataclasses import dataclass, field

from mission_models import (
    Capability, CheckKind, Condition, EvidenceOrigin, Goal, Observation, Provenance, Stamp, Task,
    TaskKind,
)


class CollaborationError(ValueError):
    """Bad input given to the collaboration layer."""


INSPECTION = frozenset({Capability.WAYPOINT_FLIGHT, Capability.RGB_INSPECTION,
                        Capability.TARGET_DETECTION})


@dataclass(frozen=True)
class Sighting:
    """One candidate target seen by one UAV.

    The observation keeps the source UAV, its own ID, the acquisition time
    (`provenance.observed_at`) and the evidence reference (`payload_ref`).
    `viewpoint_id` is where the reporter saw it. `second_viewpoint_id` is a
    different viewpoint, supplied by search or perception, from which a
    teammate can check it.
    """
    candidate_id: str
    observation: Observation
    viewpoint_id: str
    second_viewpoint_id: str

    def __post_init__(self) -> None:
        for name in ("candidate_id", "viewpoint_id", "second_viewpoint_id"):
            value = getattr(self, name)
            if not isinstance(value, str) or not value:
                raise CollaborationError(f"Sighting.{name} must be a nonempty string")
        if not isinstance(self.observation, Observation):
            raise CollaborationError("Sighting.observation must be an Observation")
        if self.second_viewpoint_id == self.viewpoint_id:
            raise CollaborationError("The second viewpoint must differ from the reporter's viewpoint")

    @property
    def source_uav(self) -> str:
        return self.observation.source_uav_id


@dataclass(frozen=True)
class Finding:
    """A sighting as mission control stored it, with the local receipt time."""
    sighting: Sighting
    received_at: Stamp


@dataclass
class CandidateState:
    """Everything known about one candidate. `status` is one of CANDIDATE_STATES."""
    candidate_id: str
    reporter: str
    reporter_viewpoint: str
    second_viewpoint: str
    task_id: str | None
    findings: list = field(default_factory=list)  # Finding records, in receipt order.
    status: str = "pending"
    reason: str = "waiting for a teammate"
    evidence_ids: tuple = ()


CANDIDATE_STATES = ("pending", "awaiting_success", "confirmed", "rejected", "unresolved")


class Collaboration:
    """Shared findings and verification requests for one run.

    `scheduler` is the TaskScheduler for the run. `assigner` is an optional
    RoleAssigner; when given, scheduling and reports go through it so role
    choice stays with the role feature. `fleet` lists every UAV in the run.
    """

    def __init__(self, scheduler, fleet, assigner=None, verify_priority: int = 0,
                 verify_attempts: int = 2) -> None:
        if not fleet or len(set(fleet)) != len(fleet):
            raise CollaborationError("The fleet needs at least one UAV and no repeated IDs")
        self.scheduler = scheduler
        self.assigner = assigner
        self.fleet = tuple(sorted(fleet))
        self.verify_priority = verify_priority
        self.verify_attempts = verify_attempts
        self.candidates: dict = {}    # Candidate ID -> CandidateState.
        self.observations: dict = {}  # Observation ID -> Finding, to spot repeat deliveries.

    @property
    def run(self) -> str:
        return self.scheduler.run

    def log(self, now: float, event: str, **details) -> None:
        """Collaboration events share the scheduler's log, so there is one timeline."""
        self.scheduler.log(now, event, **details)

    # --- Shared sightings (COLLAB-R1, COLLAB-R2) ---

    def receive_sighting(self, sighting: Sighting, now: float) -> str:
        """Store a sighting once and ask for one teammate verification per candidate.

        A repeat delivery of the same observation has no further effect. A new
        observation of a known candidate is added to its findings but does not
        create another task. Returns and logs what happened.
        """
        problem = self.sighting_problem(sighting, now)
        if problem:
            self.log(now, "sighting_refused", candidate=sighting.candidate_id,
                     source=sighting.source_uav, observation=sighting.observation.id,
                     reason=problem)
            return "refused: " + problem
        observation = sighting.observation
        earlier = self.observations.get(observation.id)
        if earlier is not None:
            if earlier.sighting != sighting:
                self.log(now, "sighting_refused", candidate=sighting.candidate_id,
                         observation=observation.id,
                         reason="observation ID reused with different content")
                return "refused: observation ID reused with different content"
            self.log(now, "sighting_duplicate", candidate=sighting.candidate_id,
                     observation=observation.id, source=sighting.source_uav)
            return "ignored: duplicate"
        finding = Finding(sighting, self.scheduler.stamp(now))
        self.observations[observation.id] = finding
        details = {"candidate": sighting.candidate_id, "source": sighting.source_uav,
                   "observation": observation.id, "captured_at": observation.provenance.observed_at.seconds,
                   "received_at": now, "evidence": observation.payload_ref,
                   "viewpoint": sighting.viewpoint_id}
        candidate = self.candidates.get(sighting.candidate_id)
        if candidate is not None:
            candidate.findings.append(finding)
            self.log(now, "sighting_merged", task=candidate.task_id, **details)
            return "merged"
        candidate = CandidateState(sighting.candidate_id, sighting.source_uav, sighting.viewpoint_id,
                                   sighting.second_viewpoint_id, None, [finding])
        self.candidates[sighting.candidate_id] = candidate
        self.log(now, "sighting_reported", **details)
        self.request_verification(candidate, now)
        return "reported"

    def sighting_problem(self, sighting: Sighting, now: float) -> str | None:
        """Why a sighting cannot be used, or None."""
        if not isinstance(sighting, Sighting):
            raise CollaborationError("receive_sighting needs a Sighting")
        observation = sighting.observation
        provenance = observation.provenance
        if sighting.source_uav not in self.fleet:
            return f"source {sighting.source_uav} is not in this run's fleet"
        if provenance.origin != EvidenceOrigin.OPERATIONAL:
            return "evaluation-only observation cannot be used as live evidence"
        if provenance.observed_at.clock_id != self.scheduler.clock_id:
            return f"observation time is on clock {provenance.observed_at.clock_id}"
        if provenance.observed_at.seconds > now:
            return "observation time is later than its receipt"
        return None

    def request_verification(self, candidate: CandidateState, now: float) -> None:
        """Add one VERIFY_TARGET task and keep the reporter off it."""
        task = verification_task(candidate, self.scheduler.stamp(now), self.verify_priority,
                                 self.verify_attempts)
        candidate.task_id = task.id
        self.scheduler.exclude_uav(task.id, candidate.reporter,
                                   "reporter cannot verify its own sighting")
        self.scheduler.add_task(task, now)
        self.log(now, "verification_requested", candidate=candidate.candidate_id, task=task.id,
                 reporter=candidate.reporter, verification_view=candidate.second_viewpoint)

    # --- Scheduling ---

    def schedule(self, uavs, routes, constraints, now: float) -> list:
        """Run one scheduling round through the role assigner (if any) or the scheduler.

        Afterwards every verification that is still waiting is logged with the
        scheduler's reason, so a missing teammate is visible.
        """
        if self.assigner is not None:
            attempts = self.assigner.assign(uavs, routes, constraints, now)
        else:
            attempts = self.scheduler.schedule(uavs, routes, constraints, now)
        self._log_waiting_verifications(now)
        return attempts

    def _log_waiting_verifications(self, now: float) -> None:
        for candidate_id in sorted(self.candidates):
            candidate = self.candidates[candidate_id]
            if candidate.status != "pending" or candidate.task_id is None:
                continue
            if self.scheduler.active_attempt(task_id=candidate.task_id) is not None:
                continue
            entry = self.scheduler.tasks[candidate.task_id]
            candidate.reason = f"no teammate assigned: {entry.reason}"
            self.log(now, "verification_waiting", candidate=candidate_id, task=candidate.task_id,
                     reason=entry.reason)

    def summary(self) -> list:
        """Plain text lines for every candidate."""
        lines = []
        for candidate_id in sorted(self.candidates):
            candidate = self.candidates[candidate_id]
            lines.append(f"candidate {candidate_id}: {candidate.status}, reported by "
                         f"{candidate.reporter}, {len(candidate.findings)} finding(s), "
                         f"{candidate.reason}")
        return lines


def verification_task(candidate: CandidateState, created_at: Stamp, priority: int,
                      max_attempts: int) -> Task:
    """The teammate check for one candidate: inspect the second viewpoint and confirm the target."""
    task_id = f"verify-{candidate.candidate_id}"
    view = candidate.second_viewpoint
    return Task(
        id=task_id, kind=TaskKind.VERIFY_TARGET,
        goal=Goal(target_id=candidate.candidate_id, viewpoint_ids=(view,)),
        priority=priority, required_capabilities=INSPECTION, preconditions=(), ongoing_guards=(),
        completion_criteria=(
            Condition(f"{task_id}-view", CheckKind.VIEWPOINTS_INSPECTED, task_id, required_ids=(view,)),
            Condition(f"{task_id}-confirmed", CheckKind.TARGET_VERIFIED, candidate.candidate_id),
        ),
        created=Provenance("collaboration", created_at, 1), max_attempts=max_attempts,
    )
