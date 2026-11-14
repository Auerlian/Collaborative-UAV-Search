"""Local protocol prototype, NOT a controller, ROS API or replacement composer.

Only trusted in-process mocks are supported. Geometry, producer algorithms,
authentication, persistent recovery and runtime safety belong to future adapters.
See MISSION_MODELS.md for record meanings and how Phase relates to Assignment status.
"""
from __future__ import annotations

from dataclasses import dataclass, replace
from enum import Enum
from math import isfinite
from typing import Union

from mission_models import (
    AltitudeBand, AssignmentStatus, Capability, EvidenceOrigin, GuardResponse, RoleKind, Stamp,
    TaskKind,
)
from mission_models import TruthValue as Truth


class Refused(ValueError):
    """Invalid input or transition; caller must retain the previous state."""


@dataclass(frozen=True)
class MapRef:
    id: str
    revision: int
    frame: str

    def __post_init__(self) -> None:
        if not self.id or not self.frame or self.revision < 1:
            raise Refused("Invalid map reference")


@dataclass(frozen=True)
class ExecutionKey:
    run: str
    coordinator_epoch: str
    executor_boot: str
    uav: str
    task: str
    assignment: str
    assignment_version: int
    policy_version: int

    def __post_init__(self) -> None:
        if (not all((self.run, self.coordinator_epoch, self.executor_boot,
                     self.uav, self.task, self.assignment))
                or self.assignment_version < 1 or self.policy_version < 1):
            raise Refused("Invalid execution correlation key")


class FactKind(str, Enum):
    CAPABILITIES = "capabilities"
    ENTRY_ALLOWED = "entry_allowed"
    ROUTE_VALID = "route_valid"
    FRONTIER_DONE = "frontier_done"
    VIEWS_DONE = "views_done"
    TARGET_VERIFIED = "target_verified"
    INCIDENT_OBSERVED = "incident_observed"
    ATTEMPT_FAILED = "attempt_failed"


@dataclass(frozen=True)
class FactKey:
    kind: FactKind
    subject: str


@dataclass(frozen=True)
class BooleanValue:
    value: bool


@dataclass(frozen=True)
class CapabilitiesValue:
    values: frozenset[Capability]


@dataclass(frozen=True)
class ViewsValue:
    values: frozenset[str]


FactValue = Union[BooleanValue, CapabilitiesValue, ViewsValue]


@dataclass(frozen=True)
class Fact:
    id: str
    key: FactKey
    value: FactValue
    captured_at: Stamp
    map_ref: MapRef | None = None
    execution: ExecutionKey | None = None

    def __post_init__(self) -> None:
        expected = {FactKind.CAPABILITIES: CapabilitiesValue,
                    FactKind.VIEWS_DONE: ViewsValue}.get(self.key.kind, BooleanValue)
        if not self.id or not self.key.subject or type(self.value) is not expected:
            raise Refused("Invalid fact identity or payload type")
        if isinstance(self.value, BooleanValue) and type(self.value.value) is not bool:
            raise Refused("Boolean facts require a bool")
        if isinstance(self.value, (CapabilitiesValue, ViewsValue)):
            if not isinstance(self.value.values, frozenset):
                raise Refused("Fact sets must be immutable")
            item_type = Capability if expected is CapabilitiesValue else str
            if any(type(v) is not item_type or not v for v in self.value.values):
                raise Refused("Invalid fact set member")


@dataclass(frozen=True)
class Authority:
    """Exact field/subject writer; boot adoption is an explicit external operation."""
    key: FactKey
    producer: str
    boot: str
    stream: str


@dataclass(frozen=True)
class Update:
    """Decoded local event; not a wire schema. Receipt time is receiver-attached."""
    run: str
    producer: str
    boot: str
    stream: str
    sequence: int
    fact: Fact
    origin: EvidenceOrigin = EvidenceOrigin.OPERATIONAL

    @property
    def stream_key(self) -> tuple[str, str, str]:
        return self.producer, self.boot, self.stream


@dataclass(frozen=True)
class StoredFact:
    update: Update
    received_at: Stamp


@dataclass(frozen=True)
class FactStore:
    run: str
    authorities: tuple[Authority, ...]
    revision: int = 0
    current: tuple[StoredFact, ...] = ()
    journal: tuple[StoredFact, ...] = ()

    def __post_init__(self) -> None:
        if not self.run or len({a.key for a in self.authorities}) != len(self.authorities):
            raise Refused("One configured writer per fact key is required")


def age(now: Stamp, earlier: Stamp) -> float | None:
    if now.clock_id != earlier.clock_id or now.seconds < earlier.seconds:
        return None
    return now.seconds - earlier.seconds


def reduce_update(store: FactStore, update: Update, received_at: Stamp) -> FactStore:
    """Atomic patch of one facet. No timestamp-based last-writer-wins."""
    expected = Authority(update.fact.key, update.producer, update.boot, update.stream)
    if (update.run != store.run or update.origin != EvidenceOrigin.OPERATIONAL
            or expected not in store.authorities or update.sequence < 1):
        raise Refused("Wrong run, origin, authority or unreconciled producer boot")
    if update.fact.execution and update.fact.execution.run != store.run:
        raise Refused("Evidence belongs to a different run")
    stream = tuple(x for x in store.journal if x.update.stream_key == update.stream_key)
    for previous in stream:
        if previous.update.sequence == update.sequence:
            if previous.update == update:
                return store  # Retransmission does not refresh evidence/liveness.
            raise Refused("Sequence reused with different content")
    if update.sequence != len(stream) + 1:
        raise Refused("Stream gap: replay or reconcile an authorised snapshot")
    if any(x.update.fact.id == update.fact.id for x in store.journal):
        raise Refused("Evidence ID is immutable and cannot be reused")
    if store.journal and age(received_at, store.journal[-1].received_at) is None:
        raise Refused("Receiver clock changed: reconcile")
    stored = StoredFact(update, received_at)
    current = tuple(x for x in store.current if x.update.fact.key != update.fact.key)
    return replace(store, revision=store.revision + 1,
                   current=current + (stored,), journal=store.journal + (stored,))


@dataclass(frozen=True)
class IsTrue:
    pass


@dataclass(frozen=True)
class HasCapabilities:
    required: frozenset[Capability]


@dataclass(frozen=True)
class ViewsInclude:
    required: frozenset[str]


Predicate = Union[IsTrue, HasCapabilities, ViewsInclude]


@dataclass(frozen=True)
class Rule:
    id: str
    key: FactKey
    predicate: Predicate
    max_age_s: float
    map_dependent: bool

    def __post_init__(self) -> None:
        if not self.id or not isfinite(self.max_age_s) or self.max_age_s <= 0:
            raise Refused("Rules need an ID and positive finite evidence age")
        expected = {FactKind.CAPABILITIES: HasCapabilities,
                    FactKind.VIEWS_DONE: ViewsInclude}.get(self.key.kind, IsTrue)
        if type(self.predicate) is not expected:
            raise Refused("Predicate does not match fact schema")
        if isinstance(self.predicate, (ViewsInclude, HasCapabilities)):
            item_type = str if expected is ViewsInclude else Capability
            if (not isinstance(self.predicate.required, frozenset)
                    or not self.predicate.required
                    or any(type(v) is not item_type or not v for v in self.predicate.required)):
                raise Refused("Required members must be a nonempty typed immutable set")
        if self.key.kind != FactKind.CAPABILITIES and not self.map_dependent:
            raise Refused("Prototype spatial facts require a map dependency")


@dataclass(frozen=True)
class Evaluation:
    rule: Rule
    value: Truth
    reason: str
    world_revision: int
    evaluated_at: Stamp
    evidence: tuple[Update, ...] = ()  # Immutable small mock payloads, not images/maps.


def evaluate(rule: Rule, store: FactStore, now: Stamp, map_ref: MapRef,
             execution: ExecutionKey | None = None,
             not_before: Stamp | None = None) -> Evaluation:
    def result(value: Truth, reason: str, evidence: tuple[Update, ...] = ()) -> Evaluation:
        return Evaluation(rule, value, reason, store.revision, now, evidence)

    item = next((x for x in store.current if x.update.fact.key == rule.key), None)
    if item is None:
        return result(Truth.UNKNOWN, "Missing evidence")
    event, fact = item.update, item.update.fact
    evidence = (event,)
    if (event.origin != EvidenceOrigin.OPERATIONAL or event.run != store.run
            or Authority(fact.key, event.producer, event.boot, event.stream) not in store.authorities):
        return result(Truth.UNKNOWN, "Evidence authority is no longer valid", evidence)
    elapsed = age(now, fact.captured_at)
    if elapsed is None or elapsed > rule.max_age_s:
        return result(Truth.UNKNOWN, "Stale, future or incomparable capture time", evidence)
    if rule.map_dependent and fact.map_ref != map_ref:
        return result(Truth.UNKNOWN, "Geometry dependency changed", evidence)
    if execution is not None and fact.execution != execution:
        return result(Truth.UNKNOWN, "Wrong execution attempt/policy", evidence)
    if not_before is not None and age(fact.captured_at, not_before) is None:
        return result(Truth.UNKNOWN, "Evidence predates applied policy", evidence)
    if isinstance(rule.predicate, IsTrue) and isinstance(fact.value, BooleanValue):
        satisfied = fact.value.value
    elif isinstance(rule.predicate, HasCapabilities) and isinstance(fact.value, CapabilitiesValue):
        satisfied = rule.predicate.required <= fact.value.values
    elif isinstance(rule.predicate, ViewsInclude) and isinstance(fact.value, ViewsValue):
        satisfied = rule.predicate.required <= fact.value.values
    else:
        return result(Truth.UNKNOWN, "Unsupported evaluator/payload", evidence)
    return result(Truth.SATISFIED if satisfied else Truth.UNSATISFIED,
                  "Authoritative fixture evidence evaluated", evidence)


def all_of(values: tuple[Truth, ...]) -> Truth:
    if Truth.UNSATISFIED in values:
        return Truth.UNSATISFIED
    return Truth.UNKNOWN if Truth.UNKNOWN in values else Truth.SATISFIED


def any_of(values: tuple[Truth, ...]) -> Truth:
    if Truth.SATISFIED in values:
        return Truth.SATISFIED
    return Truth.UNKNOWN if Truth.UNKNOWN in values else Truth.UNSATISFIED


@dataclass(frozen=True)
class MotionLimits:
    """Synthetic requests/envelope; caller must supply owner-validated real values."""
    max_speed_mps: float
    altitude: AltitudeBand
    minimum_clearance_m: float

    def __post_init__(self) -> None:
        if any(not isfinite(x) or x <= 0 for x in
               (self.max_speed_mps, self.minimum_clearance_m)):
            raise Refused("Invalid motion limits")


def compose_limits(request: MotionLimits, hard: MotionLimits) -> MotionLimits:
    if request.altitude.frame_id != hard.altitude.frame_id:
        raise Refused("Altitude frame transform is unavailable")
    low = max(request.altitude.minimum_m, hard.altitude.minimum_m)
    high = min(request.altitude.maximum_m, hard.altitude.maximum_m)
    if low > high:
        raise Refused("Altitude intersection is empty")
    return MotionLimits(min(request.max_speed_mps, hard.max_speed_mps),
                        AltitudeBand(low, high, hard.altitude.frame_id),
                        max(request.minimum_clearance_m, hard.minimum_clearance_m))


@dataclass(frozen=True)
class RoutineContract:
    id: str
    version: int
    task_kinds: frozenset[TaskKind]
    capabilities: frozenset[Capability]


@dataclass(frozen=True)
class GuardRule:
    rule: Rule
    on_false: GuardResponse
    on_unknown: GuardResponse


@dataclass(frozen=True)
class Proposal:
    """Narrow mock policy. Excludes regional constraints and actual routes."""
    key: ExecutionKey
    role: RoleKind
    task_kind: TaskKind
    routine: RoutineContract
    capability_rule: Rule
    route_rule: Rule
    completion: tuple[Rule, ...]
    map_ref: MapRef
    limits: MotionLimits
    issued_at: Stamp
    valid_until: Stamp
    guards: tuple[GuardRule, ...] = ()
    failures: tuple[Rule, ...] = ()

    def __post_init__(self) -> None:
        completion_kinds = {
            (RoleKind.EXPLORER, TaskKind.EXPLORE_FRONTIER): {FactKind.FRONTIER_DONE},
            (RoleKind.FINDER, TaskKind.SEARCH_ROOM): {FactKind.VIEWS_DONE},
            (RoleKind.FINDER, TaskKind.VERIFY_TARGET): {FactKind.VIEWS_DONE, FactKind.TARGET_VERIFIED},
            (RoleKind.INVESTIGATOR, TaskKind.INVESTIGATE_UAV): {FactKind.INCIDENT_OBSERVED},
        }.get((self.role, self.task_kind))
        if completion_kinds is None:
            raise Refused("Unsupported mock role/task combination")
        if self.task_kind not in self.routine.task_kinds or self.routine.version < 1:
            raise Refused("Routine/task mismatch")
        if (self.capability_rule.key != FactKey(FactKind.CAPABILITIES, self.key.uav)
                or not isinstance(self.capability_rule.predicate, HasCapabilities)
                or not self.routine.capabilities <= self.capability_rule.predicate.required):
            raise Refused("Capability rule must include routine requirements")
        if self.route_rule.key != FactKey(FactKind.ROUTE_VALID, self.key.task):
            raise Refused("A task-specific route attestation is mandatory")
        duration = age(self.valid_until, self.issued_at)
        if duration is None or duration <= 0:
            raise Refused("Invalid policy authority interval")
        expected_keys = {FactKey(kind, self.key.task) for kind in completion_kinds}
        if {rule.key for rule in self.completion} != expected_keys:
            raise Refused("The task requires its own typed completion evidence")
        rules = ((self.capability_rule, self.route_rule) + self.completion
                 + tuple(g.rule for g in self.guards) + self.failures)
        if len({r.id for r in rules}) != len(rules):
            raise Refused("Rule IDs must be unique within a policy")


class Phase(str, Enum):
    PROPOSED = "proposed"
    ACCEPTED = "accepted"
    APPLIED = "applied"
    CANCEL_REQUESTED = "cancel_requested"
    CANCELLED = "cancelled"
    SUCCEEDED = "succeeded"
    FAILED = "failed"
    REJECTED = "rejected"
    RECONCILE = "reconcile"


# One attempt's kernel phase shown as the domain Assignment status. See MISSION_MODELS.md.
ASSIGNMENT_STATUS_FOR_PHASE = {
    Phase.PROPOSED: AssignmentStatus.PROPOSED,
    Phase.ACCEPTED: AssignmentStatus.ACCEPTED,
    Phase.APPLIED: AssignmentStatus.RUNNING,
    Phase.CANCEL_REQUESTED: AssignmentStatus.CANCEL_REQUESTED,
    Phase.CANCELLED: AssignmentStatus.CANCELLED,
    Phase.SUCCEEDED: AssignmentStatus.SUCCEEDED,
    Phase.FAILED: AssignmentStatus.FAILED,
    Phase.REJECTED: AssignmentStatus.REJECTED,
    Phase.RECONCILE: AssignmentStatus.RECONCILIATION_REQUIRED,
}

TERMINAL = frozenset({Phase.CANCELLED, Phase.SUCCEEDED, Phase.FAILED, Phase.REJECTED})


class ReportKind(str, Enum):
    ACCEPTED = "accepted"
    APPLIED = "applied"
    CANCELLED = "cancelled"
    SUCCEEDED = "succeeded"
    FAILED = "failed"
    REJECTED = "rejected"


@dataclass(frozen=True)
class Report:
    key: ExecutionKey
    sequence: int
    kind: ReportKind
    at: Stamp
    quiescent: bool = False


@dataclass(frozen=True)
class Execution:
    proposal: Proposal
    phase: Phase = Phase.PROPOSED
    accepted: bool = False
    applied_at: Stamp | None = None
    reports: tuple[Report, ...] = ()  # Ordered receipts when using receive_report.
    proof: tuple[Evaluation, ...] = ()


def reserve_execution(ledger: tuple[Execution, ...], proposal: Proposal) -> tuple[Execution, ...]:
    """One coordinator transaction; includes proposed work in exclusivity checks."""
    for item in ledger:
        key = item.proposal.key
        if key.assignment == proposal.key.assignment:
            raise Refused("New attempts require new assignment IDs in this prototype")
        if item.phase not in TERMINAL and (key.uav == proposal.key.uav or key.task == proposal.key.task):
            raise Refused("UAV or task already has unresolved execution ownership")
    return ledger + (Execution(proposal),)


def request_cancel(execution: Execution) -> Execution:
    if execution.phase in TERMINAL:
        return execution
    if execution.phase == Phase.RECONCILE:
        raise Refused("Reconcile execution identity before sending cancellation")
    return replace(execution, phase=Phase.CANCEL_REQUESTED)


def lose_contact(execution: Execution) -> Execution:
    """Does not declare physical failure or release task/UAV/space ownership."""
    return execution if execution.phase in TERMINAL else replace(execution, phase=Phase.RECONCILE)


def check_start(proposal: Proposal, store: FactStore, now: Stamp, map_ref: MapRef) -> None:
    if store.run != proposal.key.run or proposal.map_ref != map_ref:
        raise Refused("Run or map changed")
    elapsed, remaining = age(now, proposal.issued_at), age(proposal.valid_until, now)
    if elapsed is None or remaining is None or remaining <= 0:
        raise Refused("Policy is not currently authorised")
    # Route evidence binds the exact proposed attempt, not just a task label.
    capabilities = evaluate(proposal.capability_rule, store, now, map_ref)
    route = evaluate(proposal.route_rule, store, now, map_ref, proposal.key)
    if all_of((capabilities.value, route.value)) != Truth.SATISFIED:
        raise Refused("Capabilities or mock route evidence unavailable/false/stale")
    decision = monitor(proposal, store, now, map_ref)
    if decision.responses:
        raise Refused("A guard/failure prevents start")


@dataclass(frozen=True)
class MonitorDecision:
    failure: Truth
    responses: tuple[GuardResponse, ...]


def monitor(proposal: Proposal, store: FactStore, now: Stamp, map_ref: MapRef) -> MonitorDecision:
    """Requests only: a local executor must actually implement validated responses."""
    responses = []
    if (store.run != proposal.key.run or map_ref != proposal.map_ref
            or age(now, proposal.issued_at) is None
            or age(proposal.valid_until, now) is None or now == proposal.valid_until):
        responses.append(GuardResponse.REQUEST_SAFE_TRANSITION)
    route = evaluate(proposal.route_rule, store, now, map_ref, proposal.key)
    if route.value != Truth.SATISFIED:
        responses.append(GuardResponse.REQUEST_SAFE_TRANSITION)
    for guard in proposal.guards:
        value = evaluate(guard.rule, store, now, map_ref).value
        if value == Truth.UNSATISFIED:
            responses.append(guard.on_false)
        elif value == Truth.UNKNOWN:
            responses.append(guard.on_unknown)
    failure = any_of(tuple(evaluate(
        r, store, now, map_ref,
        proposal.key if r.key.kind == FactKind.ATTEMPT_FAILED else None,
    ).value for r in proposal.failures))
    if failure == Truth.SATISFIED:
        responses.append(GuardResponse.FAIL_TASK)
        responses.append(GuardResponse.REQUEST_SAFE_TRANSITION)
    return MonitorDecision(failure, tuple(dict.fromkeys(responses)))


def reduce_report(execution: Execution, report: Report, store: FactStore,
                  now: Stamp, map_ref: MapRef) -> Execution:
    """Apply a valid report or raise Refused without changing state."""
    if not _new_report(execution, report, store, now):
        return execution
    return _apply_report(execution, report, store, now, map_ref)


def receive_report(execution: Execution, report: Report, store: FactStore,
                   now: Stamp, map_ref: MapRef) -> tuple[Execution, str | None]:
    """Record a correlated receipt even when its success claim is refused.

    The caller logs the refusal and can request cancellation. The attempt keeps
    its current phase while the next ordered report can still be processed.
    """
    if not _new_report(execution, report, store, now):
        return execution, None
    try:
        return _apply_report(execution, report, store, now, map_ref), None
    except Refused as refusal:
        if report.kind != ReportKind.SUCCEEDED:
            raise
        return replace(execution, reports=execution.reports + (report,)), str(refusal)


def _new_report(execution: Execution, report: Report, store: FactStore, now: Stamp) -> bool:
    """Check identity and stream order. The caller binds sender to UAV/boot."""
    p = execution.proposal
    if report.key != p.key or store.run != p.key.run:
        raise Refused("Late/wrong execution key or run")
    for old in execution.reports:
        if old.sequence == report.sequence:
            if old == report:
                return False
            raise Refused("Conflicting duplicate executor report")
    if report.sequence != len(execution.reports) + 1:
        raise Refused("Executor report gap; replay/reconcile")
    if age(now, report.at) is None or age(report.at, p.issued_at) is None:
        raise Refused("Report time cannot be reconciled")
    if execution.reports and age(report.at, execution.reports[-1].at) is None:
        raise Refused("Executor time moved backwards")
    if execution.phase in TERMINAL or execution.phase == Phase.RECONCILE:
        raise Refused("Terminal or unreconciled execution cannot advance")
    return True


def _apply_report(execution: Execution, report: Report, store: FactStore,
                  now: Stamp, map_ref: MapRef) -> Execution:
    p = execution.proposal
    phase, accepted, applied, proof = execution.phase, execution.accepted, execution.applied_at, ()
    cancelling = phase == Phase.CANCEL_REQUESTED
    if report.kind == ReportKind.ACCEPTED:
        if accepted or applied is not None:
            raise Refused("Unexpected acceptance")
        if not cancelling:
            check_start(p, store, now, map_ref)
            phase = Phase.ACCEPTED
        accepted = True
    elif report.kind == ReportKind.APPLIED:
        if not accepted or applied is not None:
            raise Refused("Application requires exactly one prior acceptance")
        if not cancelling:
            check_start(p, store, now, map_ref)
            phase = Phase.APPLIED
        applied = report.at  # A late ACK records fact but never clears cancellation.
    elif report.kind in (ReportKind.CANCELLED, ReportKind.FAILED, ReportKind.REJECTED):
        if not report.quiescent:
            raise Refused("Terminal report must confirm routine quiescence")
        if report.kind == ReportKind.CANCELLED and not cancelling:
            raise Refused("No cancellation was requested")
        if report.kind == ReportKind.REJECTED and (accepted or applied is not None):
            raise Refused("Cannot reject an already accepted policy; fail/cancel it")
        phase = Phase(report.kind.value)
    elif report.kind == ReportKind.SUCCEEDED:
        if applied is None or not report.quiescent or map_ref != p.map_ref:
            raise Refused("Success lacks application/quiescence/current geometry")
        # Conservative policy: delayed success after authority expiry is reconciled,
        # not automatically accepted. Historical proof recovery is future work.
        if age(p.valid_until, now) is None or now == p.valid_until:
            raise Refused("Expired authority: success needs reconciliation")
        if monitor(p, store, now, map_ref).responses:
            raise Refused("Guard/failure blocks completion; request safe transition")
        proof = tuple(evaluate(r, store, now, map_ref, p.key, applied) for r in p.completion)
        if all_of(tuple(x.value for x in proof)) != Truth.SATISFIED:
            raise Refused("Completion proof is missing, stale or belongs to another attempt")
        if any(age(report.at, e.fact.captured_at) is None for x in proof for e in x.evidence):
            raise Refused("Completion evidence postdates the success report")
        phase = Phase.SUCCEEDED
    else:
        raise Refused("Unsupported executor report")
    return replace(execution, phase=phase, accepted=accepted, applied_at=applied,
                   reports=execution.reports + (report,), proof=proof)
