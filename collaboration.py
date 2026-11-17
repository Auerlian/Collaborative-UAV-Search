"""Shared sightings and teammate verification on top of the task scheduler.

Local Python only. Sightings and second-view results are supplied by a
perception producer (mocks in the example and tests). The TaskScheduler still
picks which UAV gets the verification task; the optional RoleAssigner still
picks roles. This module creates the verification request, keeps the
reporter off it and checks the evidence that comes back. See COLLABORATION.md.
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field, replace
from enum import Enum

from coordination_kernel import (
    TERMINAL, BooleanValue, FactKey, FactKind, Phase, Report, ReportKind, ViewsValue, lose_contact,
)
from mission_models import (
    Capability, CheckKind, Condition, CoverageEstimate, EvidenceOrigin, Goal, Mission,
    MissionStatus, Observation, Provenance, Stamp, Task, TaskKind, TaskStatus,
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
class CoverageSummary:
    """Optional coverage news for one room. A newer one replaces an older one."""
    room_id: str
    coverage: CoverageEstimate


class MessageKind(str, Enum):
    CONTROL = "control"    # Executor reports and acknowledgements. Never queued behind data.
    FINDING = "finding"    # Sightings and second-view results.
    COVERAGE = "coverage"  # Replaceable coverage summaries.


PAYLOAD_TYPES = {MessageKind.FINDING: (Sighting, SecondView),
                 MessageKind.COVERAGE: (CoverageSummary,)}


@dataclass(frozen=True)
class Message:
    """One message from a UAV to mission control. `sequence` counts up per UAV and kind."""
    kind: MessageKind
    source_uav: str
    sequence: int
    payload: object

    def __post_init__(self) -> None:
        if not isinstance(self.kind, MessageKind):
            raise CollaborationError("Message.kind must be a MessageKind")
        if isinstance(self.sequence, bool) or not isinstance(self.sequence, int) or self.sequence < 1:
            raise CollaborationError("Message.sequence must be a whole number of at least 1")
        allowed = PAYLOAD_TYPES.get(self.kind)
        if allowed is not None and not isinstance(self.payload, allowed):
            raise CollaborationError(f"A {self.kind.value} message cannot carry {type(self.payload).__name__}")


class Inbox:
    """Incoming messages, split by priority.

    Control messages have their own queue and are all handled every round.
    If it is full, the sender can retry after delivery.
    Findings and coverage summaries share `optional_capacity` places.
    A coverage summary for the same UAV and room replaces the queued one.
    When the optional places are full, the oldest coverage summary is dropped
    first; a finding is dropped only when every place holds a finding.
    """

    def __init__(self, optional_capacity: int = 8, control_capacity: int = 32) -> None:
        if isinstance(optional_capacity, bool) or not isinstance(optional_capacity, int) or optional_capacity < 1:
            raise CollaborationError("optional_capacity must be a whole number of at least 1")
        if isinstance(control_capacity, bool) or not isinstance(control_capacity, int) or control_capacity < 1:
            raise CollaborationError("control_capacity must be a whole number of at least 1")
        self.optional_capacity = optional_capacity
        self.control_capacity = control_capacity
        self.control = deque()
        self.findings = deque()
        self.coverage: dict = {}  # (UAV ID, room ID) -> Message, oldest first.
        self.newest_coverage: dict = {}  # Recent (UAV ID, room ID) -> newest queued sequence.
        self.coalesced = 0

    def optional_count(self) -> int:
        return len(self.findings) + len(self.coverage)

    def put(self, message: Message) -> tuple:
        """Queue one message. Returns (outcome, dropped or refused message if any)."""
        if message.kind == MessageKind.CONTROL:
            if any(old.source_uav == message.source_uav and old.payload == message.payload
                   for old in self.control):
                return "ignored: duplicate control message", None
            if len(self.control) >= self.control_capacity:
                return "refused: control queue full; retry after delivery", message
            self.control.append(message)
            return "queued", None
        if message.kind == MessageKind.COVERAGE:
            return self._put_coverage(message)
        dropped = None
        if self.optional_count() >= self.optional_capacity:
            if not self.coverage:
                return "dropped: optional queue is full of findings", message
            dropped = self._pop_oldest_coverage()
        self.findings.append(message)
        return "queued", dropped

    def _put_coverage(self, message: Message) -> tuple:
        key = (message.source_uav, message.payload.room_id)
        if message.sequence <= self.newest_coverage.get(key, 0):
            return "ignored: older coverage summary", None
        outcome = "queued"
        dropped = None
        if key in self.coverage:
            del self.coverage[key]
            self.coalesced += 1
            outcome = "coalesced"
        elif self.optional_count() >= self.optional_capacity:
            if not self.coverage:
                return "dropped: optional queue is full of findings", message
            dropped = self._pop_oldest_coverage()
        self.coverage[key] = message
        self.newest_coverage.pop(key, None)
        self.newest_coverage[key] = message.sequence
        if len(self.newest_coverage) > self.optional_capacity:
            del self.newest_coverage[next(iter(self.newest_coverage))]
        return outcome, dropped

    def _pop_oldest_coverage(self) -> Message:
        key = next(iter(self.coverage))
        return self.coverage.pop(key)

    def take(self, budget: int) -> list:
        """Control and its required evidence, then up to `budget` optional messages."""
        messages = []
        while self.control:
            message = self.control.popleft()
            report = message.payload
            if (isinstance(report, Report) and report.kind == ReportKind.SUCCEEDED
                    and report.key.uav == message.source_uav):
                messages.extend(self._take_second_views(report))
            messages.append(message)
        while budget > 0 and (self.findings or self.coverage):
            if self.findings:
                messages.append(self.findings.popleft())
            else:
                messages.append(self._pop_oldest_coverage())
            budget -= 1
        return messages

    def _take_second_views(self, report: Report) -> list:
        """Take queued views the success report could use, leaving other findings in order."""
        key = report.key
        matching = []
        remaining = deque()
        for message in self.findings:
            view = message.payload
            if (isinstance(view, SecondView) and message.source_uav == key.uav
                    and view.observation.source_uav_id == key.uav
                    and view.task_id == key.task and view.attempt_id == key.assignment
                    and view.observation.provenance.observed_at.seconds <= report.at.seconds):
                matching.append(message)
            else:
                remaining.append(message)
        self.findings = remaining
        return matching


@dataclass(frozen=True)
class BufferedResult:
    """A result a UAV kept while out of contact, sent on reconnect with its original time.

    Exactly one of `evidence_kind` (with `evidence_value` and `captured_at`)
    or `sighting` is given. `attempt_id` is the attempt the UAV was running.
    """
    attempt_id: str
    producer: str
    captured_at: Stamp | None = None
    evidence_kind: FactKind | None = None
    evidence_value: object = None
    sighting: Sighting | None = None

    def __post_init__(self) -> None:
        has_evidence = self.evidence_kind is not None
        if has_evidence == (self.sighting is not None):
            raise CollaborationError("A buffered result carries evidence or a sighting, not both")
        if has_evidence and not isinstance(self.captured_at, Stamp):
            raise CollaborationError("Buffered evidence needs its original capture Stamp")

    @property
    def taken_at(self) -> Stamp:
        if self.sighting is not None:
            return self.sighting.observation.provenance.observed_at
        return self.captured_at


@dataclass
class ContactGap:
    """What mission control knew about one UAV when contact was lost."""
    lost_at_s: float
    prior_phases: dict  # Attempt ID -> kernel Phase before lose_contact.


class Signal(str, Enum):
    START = "start"
    ABORT = "abort"
    COMPLETE = "complete"


@dataclass(frozen=True)
class Ack:
    """A UAV's acknowledgement of one run-scoped mission command."""
    run: str
    command_id: str
    uav_id: str
    at: Stamp


@dataclass
class Command:
    """One mission-wide command and the acknowledgements received for it."""
    signal: Signal
    command_id: str
    sent_at_s: float
    acks: dict = field(default_factory=dict)  # UAV ID -> receipt time in seconds.


CLOSEOUT_STATUS = {Signal.ABORT: MissionStatus.ABORTED, Signal.COMPLETE: MissionStatus.COMPLETED}


# The lab's mock executor keeps going offline only with an applied frontier
# survey, and only until the attempt's policy expires. Everything else stops.
LAB_OFFLINE_TASKS = frozenset({TaskKind.EXPLORE_FRONTIER})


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
                 verify_attempts: int = 2, inbox: Inbox = None,
                 offline_tasks: frozenset = LAB_OFFLINE_TASKS, closeout_timeout_s: float = 5.0,
                 objective: str = "verify one target candidate with a teammate") -> None:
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
        self.inbox = inbox or Inbox()
        self.offline_tasks = frozenset(offline_tasks)
        self.gaps: dict = {}  # UAV ID -> ContactGap while out of contact.
        self.coverage: dict = {}  # (UAV ID, room ID) -> latest delivered CoverageSummary.
        self.closeout_timeout_s = closeout_timeout_s
        self.objective = objective
        self.commands: dict = {}  # Signal -> Command.
        self.closeout: Signal | None = None  # ABORT or COMPLETE once sent.
        self.mission: Mission | None = None  # Created by Start.
        self.fleet_closed: bool | None = None  # True: all acked and quiet. False: timed out.
        self.incident_ids_at_closeout = None  # Optional reader supplied by the risk register.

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
        if self.closeout is not None:
            candidate.status = "unresolved"
            candidate.reason = f"mission {self.closeout.value} sent; no new verification"
            self.log(now, "verification_not_requested", candidate=candidate.candidate_id,
                     reason=candidate.reason)
            return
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
        self.check_closeout(now)  # A late stop cannot change the timeout result.
        if self.assigner is not None:
            result = self.assigner.receive_report(report, now)
        else:
            result = self.scheduler.receive_report(report, now)
        candidate = self._candidate_for_task(report.key.task)
        if candidate is not None:
            self._follow_verification(candidate, now)
        if self.closeout is not None:
            self.check_closeout(now)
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

    # --- Message handling (COLLAB-R4) ---

    def send(self, message: Message, now: float) -> str:
        """A message arrives from a UAV. Drops are logged; queueing is not, to keep floods quiet."""
        if message.source_uav not in self.fleet:
            self.log(now, "message_refused", source=message.source_uav, kind=message.kind.value,
                     reason="source is not in this run's fleet")
            return "refused: unknown source"
        outcome, dropped = self.inbox.put(message)
        if dropped is not None and dropped.kind == MessageKind.CONTROL:
            self.log(now, "control_queue_full", source=dropped.source_uav, sequence=dropped.sequence,
                     control_capacity=self.inbox.control_capacity)
        elif dropped is not None:
            self.log(now, "message_dropped", source=dropped.source_uav, kind=dropped.kind.value,
                     sequence=dropped.sequence, reason="optional queue full",
                     optional_capacity=self.inbox.optional_capacity)
        return outcome

    def deliver(self, now: float, budget: int = 1) -> list:
        """Handle control and its required evidence, then up to `budget` optional messages."""
        results = []
        for message in self.inbox.take(budget):
            results.append(self._handle(message, now))
        return results

    def _handle(self, message: Message, now: float) -> str:
        payload = message.payload
        if message.kind == MessageKind.CONTROL:
            return self._handle_control(message, now)
        if isinstance(payload, Sighting):
            if payload.source_uav != message.source_uav:
                return self._refuse_message(message, now, "sighting source differs from sender")
            return self.receive_sighting(payload, now)
        if isinstance(payload, SecondView):
            if payload.observation.source_uav_id != message.source_uav:
                return self._refuse_message(message, now, "second view source differs from sender")
            return self.receive_second_view(payload, now)
        key = (message.source_uav, payload.room_id)
        self.coverage[key] = payload
        self.log(now, "coverage_summary_delivered", source=message.source_uav, room=payload.room_id,
                 sequence=message.sequence, fraction=payload.coverage.fraction)
        return "delivered"

    def _handle_control(self, message: Message, now: float) -> str:
        if isinstance(message.payload, Report):
            if message.payload.key.uav != message.source_uav:
                return self._refuse_message(message, now, "report is for another UAV")
            return self.receive_report(message.payload, now)
        if isinstance(message.payload, Ack):
            if message.payload.uav_id != message.source_uav:
                return self._refuse_message(message, now, "acknowledgement is for another UAV")
            return self.receive_ack(message.payload, now)
        return self._refuse_message(message, now, "unsupported control message")

    def _refuse_message(self, message: Message, now: float, reason: str) -> str:
        self.log(now, "message_refused", source=message.source_uav, kind=message.kind.value,
                 sequence=message.sequence, reason=reason)
        return "refused: " + reason

    # --- Contact gaps (COLLAB-R5) ---

    def lose_contact(self, uav_id: str, now: float) -> str:
        """Mark every unresolved attempt of this UAV for reconciliation.

        This is a communications state, not a crash. The task and UAV stay
        owned, so nothing is reassigned while the gap lasts.
        """
        if uav_id not in self.fleet:
            raise CollaborationError(f"{uav_id} is not in this run's fleet")
        if uav_id in self.gaps:
            return "ignored: already out of contact"
        self.check_closeout(now)
        prior = {}
        for index, execution in enumerate(self.scheduler.ledger):
            key = execution.proposal.key
            if key.uav != uav_id or execution.phase in TERMINAL or execution.phase == Phase.RECONCILE:
                continue
            prior[key.assignment] = execution.phase
            self._set_attempt(index, lose_contact(execution))
            self.log(now, "attempt_unreconciled", uav=uav_id, attempt=key.assignment,
                     phase_before=execution.phase.value,
                     mock_executor=self._offline_behaviour(execution))
        self.gaps[uav_id] = ContactGap(now, prior)
        self.log(now, "contact_lost", uav=uav_id, attempts=sorted(prior),
                 note="communications gap; the UAV is not declared failed")
        return "contact lost"

    def _offline_behaviour(self, execution) -> str:
        """The documented mock executor rule for an attempt that loses contact."""
        kind = execution.proposal.task_kind
        until = execution.proposal.valid_until.seconds
        if execution.phase == Phase.APPLIED and kind in self.offline_tasks:
            return f"finish {execution.proposal.routine.id} and buffer results until {until:.1f} s, then stop"
        return "stop and hold; buffer nothing"

    def reconnect(self, uav_id: str, now: float, running_attempt: str | None,
                  buffered=()) -> list:
        """Reconcile the UAV's attempts first, then use any buffered results that are still valid.

        `running_attempt` is the attempt the UAV says it is still running
        (None if it stopped). Only an applied attempt with current offline
        authority can continue. Returns one result string per buffered item.
        """
        self.check_closeout(now)
        gap = self.gaps.pop(uav_id, None)
        if gap is None:
            self.log(now, "reconnect_refused", uav=uav_id, reason="UAV was not out of contact")
            return []
        self.log(now, "contact_restored", uav=uav_id, gap_s=now - gap.lost_at_s,
                 running_attempt=running_attempt)
        usable = set()
        for attempt_id, prior in sorted(gap.prior_phases.items()):
            if self._reconcile_attempt(uav_id, attempt_id, prior, running_attempt, now):
                usable.add(attempt_id)
        results = []
        for item in sorted(buffered, key=lambda b: b.taken_at.seconds):
            results.append(self._use_buffered(uav_id, item, gap, usable, now))
        self.check_closeout(now)
        return results

    def _reconcile_attempt(self, uav_id: str, attempt_id: str, prior: Phase,
                           running_attempt: str | None, now: float) -> bool:
        """Put the attempt back to its phase before the gap. Returns True if it may continue."""
        index = self.scheduler.find_attempt(attempt_id)
        execution = self.scheduler.ledger[index]
        if execution.phase != Phase.RECONCILE:
            return False
        self._set_attempt(index, replace(execution, phase=prior))
        problem = None
        if self.closeout is not None:
            problem = f"mission {self.closeout.value} sent during the contact gap"
        elif running_attempt != attempt_id:
            problem = f"{uav_id} reports {running_attempt or 'no attempt'}, not {attempt_id}"
        elif now >= execution.proposal.valid_until.seconds:
            problem = "policy expired during the contact gap"
        elif prior != Phase.APPLIED:
            problem = f"attempt was {prior.value} when contact was lost; restart it cleanly"
        elif execution.proposal.task_kind not in self.offline_tasks:
            problem = f"the mock executor may not keep working on {execution.proposal.task_kind.value} offline"
        if problem is None:
            self.log(now, "attempt_reconciled", uav=uav_id, attempt=attempt_id, phase=prior.value)
            return True
        self.log(now, "attempt_reconciled", uav=uav_id, attempt=attempt_id, phase=prior.value,
                 problem=problem)
        if prior != Phase.CANCEL_REQUESTED:
            self.scheduler.cancel(attempt_id, problem, now, retry=self.may_retry())
        return False

    def may_retry(self) -> bool:
        """Stopped work may be offered again only while no Abort or Complete has been sent."""
        return self.closeout is None

    def _use_buffered(self, uav_id: str, item: BufferedResult, gap: ContactGap,
                      usable: set, now: float) -> str:
        problem = self._buffered_problem(uav_id, item, gap, usable, now)
        details = {"uav": uav_id, "attempt": item.attempt_id, "captured_at": item.taken_at.seconds}
        if problem:
            self.log(now, "buffered_result_refused", reason=problem, **details)
            return "refused: " + problem
        self.log(now, "buffered_result_used", **details)
        if item.sighting is not None:
            return self.receive_sighting(item.sighting, now)
        return self.scheduler.record_evidence(item.attempt_id, item.evidence_kind, item.evidence_value,
                                              item.producer, item.captured_at.seconds, now)

    def _buffered_problem(self, uav_id: str, item: BufferedResult, gap: ContactGap,
                          usable: set, now: float) -> str | None:
        """Check that the result belongs to a reconciled attempt and is still usable."""
        if item.attempt_id not in gap.prior_phases:
            return f"{item.attempt_id} was not running on {uav_id} when contact was lost"
        if item.attempt_id not in usable:
            return f"{item.attempt_id} could not be reconciled"
        execution = self.scheduler.ledger[self.scheduler.find_attempt(item.attempt_id)]
        proposal = execution.proposal
        if item.sighting is not None and item.sighting.source_uav != uav_id:
            return "buffered sighting is from another UAV"
        taken = item.taken_at
        if taken.clock_id != self.scheduler.clock_id:
            return f"capture time is on clock {taken.clock_id}"
        if taken.seconds > now:
            return "capture time is later than reconnect"
        if taken.seconds < execution.applied_at.seconds or taken.seconds >= proposal.valid_until.seconds:
            return "captured outside the attempt's policy time"
        if item.evidence_kind is not None:
            newer = self._newer_evidence(FactKey(item.evidence_kind, proposal.key.task), proposal.key, taken)
            if newer:
                return newer
        return None

    def _newer_evidence(self, key: FactKey, execution_key, taken: Stamp) -> str | None:
        for stored in self.scheduler.store.current:
            fact = stored.update.fact
            if fact.key == key and fact.execution == execution_key and fact.captured_at.seconds > taken.seconds:
                return f"older than {key.kind.value} evidence already held ({fact.captured_at.seconds:.1f} s)"
        return None

    def _set_attempt(self, index: int, execution) -> None:
        ledger = self.scheduler.ledger
        self.scheduler.ledger = ledger[:index] + (execution,) + ledger[index + 1:]

    # --- Mission signals (COLLAB-R6, COLLAB-R7) ---

    def send_signal(self, signal: Signal, now: float, reason: str = "") -> str:
        """Send Start, Abort or Complete to the whole fleet once per run.

        A repeat of the same signal is ignored. Abort and Complete stop new
        dispatch and ask the executor to stop every unresolved attempt through
        the scheduler's cancel. They do not disable motors. Complete is only
        accepted once the objective is met. Only one of Abort or Complete is
        used per run.
        """
        if not isinstance(signal, Signal):
            raise CollaborationError("send_signal needs a Signal")
        if signal in self.commands:
            self.log(now, "signal_repeated", signal=signal.value,
                     command=self.commands[signal].command_id)
            return "ignored: already sent"
        problem = self._signal_problem(signal)
        if problem:
            self.log(now, "signal_refused", signal=signal.value, reason=problem)
            return "refused: " + problem
        command = Command(signal, f"{self.run}/{signal.value}", now)
        self.commands[signal] = command
        self.log(now, "signal_sent", signal=signal.value, command=command.command_id,
                 expected=list(self.fleet), reason=reason)
        if signal == Signal.START:
            criteria = (Condition("objective", CheckKind.TARGET_VERIFIED, self.run),)
            self.mission = Mission(self.run, self.objective, MissionStatus.RUNNING,
                                   self.scheduler.stamp(now), criteria)
            return "sent"
        self.closeout = signal
        if signal == Signal.ABORT:
            self.mission = replace(self.mission, abort_reason=reason or "operator abort")
        self._stop_all_work(signal, now)
        return "sent"

    def _signal_problem(self, signal: Signal) -> str | None:
        if signal == Signal.START:
            return None
        if Signal.START not in self.commands:
            return "mission has not been started"
        if self.closeout is not None:
            return f"{self.closeout.value} is already in progress"
        if signal == Signal.COMPLETE and self.objective_met_by is None:
            return "objective is not met; use Abort to stop early"
        return None

    def _stop_all_work(self, signal: Signal, now: float) -> None:
        """Ask every unresolved attempt to stop, without retry. Out-of-contact attempts wait."""
        for execution in self.scheduler.ledger:
            key = execution.proposal.key
            if execution.phase in TERMINAL or execution.phase == Phase.CANCEL_REQUESTED:
                continue
            if execution.phase == Phase.RECONCILE:
                self.log(now, "stop_waiting_for_contact", attempt=key.assignment, uav=key.uav,
                         signal=signal.value)
                continue
            self.scheduler.cancel(key.assignment, f"mission {signal.value}", now, retry=False)
        self.log(now, "dispatch_stopped", signal=signal.value,
                 note="routines are asked to stop; motors are not disabled by mission control")

    def receive_ack(self, ack: Ack, now: float) -> str:
        """Record one acknowledgement with a timestamp between command send and receipt."""
        if not isinstance(ack, Ack):
            raise CollaborationError("receive_ack needs an Ack")
        command = next((c for c in self.commands.values() if c.command_id == ack.command_id), None)
        problem = None
        if ack.run != self.run:
            problem = f"acknowledgement is for run {ack.run}"
        elif command is None:
            problem = f"unknown command {ack.command_id}"
        elif ack.uav_id not in self.fleet:
            problem = f"{ack.uav_id} is not in this run's fleet"
        elif not isinstance(ack.at, Stamp) or ack.at.clock_id != self.scheduler.clock_id:
            problem = "acknowledgement needs a timestamp on the run clock"
        elif not command.sent_at_s <= ack.at.seconds <= now:
            problem = "acknowledgement time is outside command send and receipt"
        if problem:
            self.log(now, "ack_refused", uav=ack.uav_id, command=ack.command_id, reason=problem)
            return "refused: " + problem
        if ack.uav_id in command.acks:
            self.log(now, "ack_duplicate", uav=ack.uav_id, command=ack.command_id)
            return "ignored: duplicate"
        if command.signal != Signal.START:
            self.check_closeout(now)
        command.acks[ack.uav_id] = now
        self.log(now, "signal_acknowledged", signal=command.signal.value, command=command.command_id,
                 uav=ack.uav_id, acked_at=ack.at.seconds)
        if command.signal != Signal.START:
            self.check_closeout(now)
        return "acknowledged"

    def check_closeout(self, now: float) -> str:
        """Close the fleet when every UAV acknowledged and no attempt or contact gap is left.

        After `closeout_timeout_s` the closeout ends anyway. Either outcome
        records missing acknowledgements, unresolved attempts and known incidents.
        """
        if self.closeout is None:
            return "no closeout"
        if self.fleet_closed is not None:
            return "closed" if self.fleet_closed else "timed out"
        command = self.commands[self.closeout]
        missing = [uav_id for uav_id in self.fleet if uav_id not in command.acks]
        unresolved = [f"{e.proposal.key.assignment} ({e.phase.value})" for e in self.scheduler.ledger
                      if e.phase not in TERMINAL]
        out_of_contact = sorted(self.gaps)
        timed_out = now >= command.sent_at_s + self.closeout_timeout_s
        if (missing or unresolved or out_of_contact) and not timed_out:
            return "waiting"
        self.fleet_closed = not (missing or unresolved or out_of_contact)
        self.mission = replace(self.mission, status=CLOSEOUT_STATUS[self.closeout])
        event = "mission_closed" if self.fleet_closed else "closeout_timed_out"
        incidents = self.incident_ids_at_closeout() if self.incident_ids_at_closeout else []
        self.log(now, event, signal=self.closeout.value, status=self.mission.status.value,
                 objective_met_by=self.objective_met_by, missing_acks=missing,
                 unresolved_attempts=unresolved, contact_lost=out_of_contact,
                 unresolved_incidents=incidents)
        return "closed" if self.fleet_closed else "timed out"

    # --- Scheduling ---

    def schedule(self, uavs, routes, constraints, now: float) -> list:
        """Run one scheduling round through the role assigner (if any) or the scheduler.

        Nothing is dispatched before Start or after Abort/Complete, and only
        UAVs that acknowledged Start and are in contact are offered work. Every
        verification that is still waiting is logged with the scheduler's
        reason, so a missing teammate is visible.
        """
        start = self.commands.get(Signal.START)
        if start is None or self.closeout is not None:
            reason = "mission not started" if start is None else f"mission {self.closeout.value} sent"
            self.log(now, "dispatch_blocked", reason=reason)
            return []
        uavs = list(uavs)
        ready = [uav for uav in uavs if uav.id in start.acks and uav.id not in self.gaps]
        waiting = sorted(uav.id for uav in uavs if uav.id not in start.acks)
        if waiting:
            self.log(now, "start_not_acknowledged", uavs=waiting,
                     reason="no work until the UAV acknowledges Start")
        for uav_id in sorted(self.gaps):
            self.log(now, "work_held_for_contact", uav=uav_id,
                     attempts=sorted(self.gaps[uav_id].prior_phases),
                     reason="existing attempts stay with this UAV and no new work is offered")
        if self.assigner is not None:
            attempts = self.assigner.assign(ready, routes, constraints, now)
        else:
            attempts = self.scheduler.schedule(ready, routes, constraints, now)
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
        """Plain text lines for the mission and every candidate."""
        lines = []
        if self.mission is not None:
            fleet = {None: "fleet still active", True: "fleet closed", False: "fleet closeout timed out"}
            lines.append(f"mission {self.mission.id}: {self.mission.status.value}, objective met by "
                         f"{self.objective_met_by or 'nothing'}, {fleet[self.fleet_closed]}")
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
