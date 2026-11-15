"""Shared sightings and teammate verification on top of the task scheduler.

Local Python only. Sightings and second-view results are supplied by a
perception producer (mocks in the example and tests). The TaskScheduler still
picks which UAV gets the verification task; the optional RoleAssigner still
picks roles. This module creates the verification request, keeps the
reporter off it and checks the evidence that comes back. See COLLABORATION.md.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum

from coordination_kernel import BooleanValue, FactKind, Phase, ViewsValue
from mission_models import (
    Capability, CheckKind, Condition, EvidenceOrigin, Goal, Observation, Provenance, Stamp, Task,
    TaskKind, TaskStatus,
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


class Verdict(str, Enum):
    CONFIRMED = "confirmed"
    REJECTED = "rejected"
    INCONCLUSIVE = "inconclusive"  # For example occluded or out of focus; not a no.


@dataclass(frozen=True)
class SecondView:
    """A teammate's result from the second viewpoint, tied to one task attempt.

    `observation` is the verifier's own observation (its source UAV, time and
    evidence reference). The verdict comes from the perception producer named
    in `observation.provenance.producer`.
    """
    candidate_id: str
    task_id: str
    attempt_id: str
    viewpoint_id: str
    verdict: Verdict
    observation: Observation

    def __post_init__(self) -> None:
        if not isinstance(self.verdict, Verdict):
            raise CollaborationError("SecondView.verdict must be a Verdict")
        if not isinstance(self.observation, Observation):
            raise CollaborationError("SecondView.observation must be an Observation")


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
        self.second_views: dict = {}  # Observation ID -> SecondView already used.
        self.objective_met_by: str | None = None  # First confirmed candidate.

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

    # --- Teammate evidence (COLLAB-R3) ---

    def receive_second_view(self, view: SecondView, now: float) -> str:
        """Check a teammate's result and pass usable evidence to the scheduler.

        Confirmed: record the viewpoint and the confirmation for this attempt;
        the candidate is confirmed only when the kernel accepts the attempt's
        success report. Rejected: record a negative confirmation and stop the
        attempt without retry. Inconclusive: record nothing and stop the
        attempt so another try (if any are left) can start.
        """
        if not isinstance(view, SecondView):
            raise CollaborationError("receive_second_view needs a SecondView")
        details = {"candidate": view.candidate_id, "task": view.task_id,
                   "attempt": view.attempt_id, "verdict": view.verdict.value,
                   "observation": view.observation.id}
        earlier = self.second_views.get(view.observation.id)
        if earlier is not None:
            if earlier == view:
                self.log(now, "second_view_duplicate", **details)
                return "ignored: duplicate"
            return self._refuse_view(now, "observation ID reused with different content", details)
        problem = self.second_view_problem(view, now)
        if problem:
            return self._refuse_view(now, problem, details)
        self.second_views[view.observation.id] = view
        candidate = self.candidates[view.candidate_id]
        if view.verdict == Verdict.INCONCLUSIVE:
            candidate.reason = f"second view {view.observation.id} was inconclusive"
            self.log(now, "second_view_inconclusive", **details)
            self.scheduler.cancel(view.attempt_id, "second view inconclusive", now, retry=True)
            return "inconclusive"
        confirmed = view.verdict == Verdict.CONFIRMED
        refusal = self._record_view_evidence(view, confirmed, now)
        if refusal:
            del self.second_views[view.observation.id]
            return self._refuse_view(now, refusal, details)
        candidate.evidence_ids += (view.observation.id,)
        if confirmed:
            candidate.status = "awaiting_success"
            candidate.reason = f"confirmed by {view.observation.source_uav_id}; waiting for the attempt to finish"
            self.log(now, "second_view_confirmed", verifier=view.observation.source_uav_id,
                     evidence=view.observation.payload_ref, **details)
            return "confirmed"
        candidate.status = "rejected"
        candidate.reason = f"rejected by {view.observation.source_uav_id} ({view.observation.id})"
        self.log(now, "second_view_rejected", verifier=view.observation.source_uav_id,
                 evidence=view.observation.payload_ref, **details)
        self.scheduler.cancel(view.attempt_id, "teammate rejected the candidate", now, retry=False)
        return "rejected"

    def second_view_problem(self, view: SecondView, now: float) -> str | None:
        """Why a second view does not belong to the current candidate, task and attempt."""
        candidate = self.candidates.get(view.candidate_id)
        if candidate is None:
            return "unknown candidate"
        if view.task_id != candidate.task_id:
            return f"task {view.task_id} is not the verification task for {view.candidate_id}"
        if candidate.status != "pending":
            return f"candidate is already {candidate.status}"
        owner = self.scheduler.active_attempt(task_id=view.task_id)
        if owner is None or owner.proposal.key.assignment != view.attempt_id:
            current = owner.proposal.key.assignment if owner else "none"
            return f"attempt {view.attempt_id} is not the current attempt (current: {current})"
        if owner.phase != Phase.APPLIED:
            return f"attempt is {owner.phase.value}, not running"
        source = view.observation.source_uav_id
        if source != owner.proposal.key.uav:
            return f"observation is from {source}, but the attempt runs on {owner.proposal.key.uav}"
        if source == candidate.reporter:
            return "reporter cannot verify its own sighting"
        if view.viewpoint_id != candidate.second_viewpoint:
            return f"viewpoint {view.viewpoint_id} is not the requested {candidate.second_viewpoint}"
        provenance = view.observation.provenance
        if provenance.origin != EvidenceOrigin.OPERATIONAL:
            return "evaluation-only observation cannot be used as live evidence"
        captured = provenance.observed_at
        if captured.clock_id != self.scheduler.clock_id or captured.seconds > now:
            return "observation time is on another clock or later than its receipt"
        if captured.seconds < owner.applied_at.seconds:
            return "observation was taken before this attempt was running"
        return None

    def _record_view_evidence(self, view: SecondView, confirmed: bool, now: float) -> str | None:
        """Record viewpoint and verdict evidence for the attempt. Returns a refusal or None."""
        producer = view.observation.provenance.producer
        captured = view.observation.provenance.observed_at.seconds
        evidence = ((FactKind.VIEWS_DONE, ViewsValue(frozenset({view.viewpoint_id}))),
                    (FactKind.TARGET_VERIFIED, BooleanValue(confirmed)))
        for kind, value in evidence:
            result = self.scheduler.record_evidence(view.attempt_id, kind, value, producer,
                                                    captured, now)
            if result != "recorded":
                return f"{kind.value} evidence {result}"
        return None

    def _refuse_view(self, now: float, reason: str, details: dict) -> str:
        self.log(now, "second_view_refused", reason=reason, **details)
        return "refused: " + reason

    # --- Executor reports ---

    def receive_report(self, report, now: float) -> str:
        """Pass an executor report on, then update the candidate for a verification attempt."""
        if self.assigner is not None:
            result = self.assigner.receive_report(report, now)
        else:
            result = self.scheduler.receive_report(report, now)
        candidate = self._candidate_for_task(report.key.task)
        if candidate is not None:
            self._follow_verification(candidate, now)
        return result

    def _candidate_for_task(self, task_id: str) -> CandidateState | None:
        for candidate in self.candidates.values():
            if candidate.task_id == task_id:
                return candidate
        return None

    def _follow_verification(self, candidate: CandidateState, now: float) -> None:
        """Copy the verification task's outcome onto the candidate."""
        entry = self.scheduler.tasks[candidate.task_id]
        status = entry.task.status
        if status == TaskStatus.COMPLETED and candidate.status == "awaiting_success":
            candidate.status = "confirmed"
            candidate.reason = entry.reason
            self.log(now, "target_verified", candidate=candidate.candidate_id,
                     task=candidate.task_id, reporter=candidate.reporter,
                     evidence=list(candidate.evidence_ids))
            if self.objective_met_by is None:
                self.objective_met_by = candidate.candidate_id
                self.log(now, "objective_met", candidate=candidate.candidate_id,
                         note="fleet closeout is separate; send Complete")
        elif status == TaskStatus.PENDING and candidate.status == "awaiting_success":
            candidate.status = "pending"
            candidate.reason = entry.reason
        elif status in (TaskStatus.FAILED, TaskStatus.CANCELLED) and candidate.status in (
                "pending", "awaiting_success"):
            candidate.status = "unresolved"
            candidate.reason = f"verification task {status.value}: {entry.reason}"
            self.log(now, "verification_unresolved", candidate=candidate.candidate_id,
                     task=candidate.task_id, reason=candidate.reason)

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
