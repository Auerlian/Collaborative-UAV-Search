"""Evidence-backed restrictions for mission control.

Local Python only. Risk reports and clearance evidence come from their owners
(mapping, perception, an operator); the example and tests use labelled mocks.
Times are seconds on the scheduler's run clock. See RISK_MANAGEMENT.md.
"""
from __future__ import annotations

from dataclasses import dataclass, field, replace
from enum import Enum

from coordination_kernel import TERMINAL, BooleanValue, FactKind, Phase, lose_contact
from mission_models import (
    CheckKind, Condition, ConstraintKind, EvidenceOrigin, Goal, OperatingConstraint, Provenance, Risk,
    RiskSeverity, RiskStatus, Stamp, Task, TaskKind, TaskStatus,
)
from task_assignment import FINISHED


class RiskError(ValueError):
    """Bad input given to the risk register."""


@dataclass(frozen=True)
class RiskRule:
    """What one kind of risk means for the mission.

    Every rule here closes its region with a keep-out. `operator_only` means
    only an authorised operator can lift it, because no agreed sensor can show
    the area is clear. `review_after_s` is how long the assessment is trusted
    before someone has to look at it again (None means no review time).
    """
    category: str
    severity: RiskSeverity
    status: RiskStatus
    operator_only: bool
    review_after_s: float | None


# A stale pose is not in this table: the scheduler already refuses a UAV
# whose pose is too old, and gives that as the reason.
RULES = {
    "blocked_doorway": RiskRule("route-obstruction", RiskSeverity.HIGH, RiskStatus.CONFIRMED,
                                operator_only=False, review_after_s=60.0),
    # Contact loss only suggests the UAV may still be in its last known area.
    "lost_contact": RiskRule("uav-contact-lost", RiskSeverity.HIGH, RiskStatus.SUSPECTED,
                             operator_only=True, review_after_s=30.0),
    "downed_uav": RiskRule("downed-uav-occupancy", RiskSeverity.CRITICAL, RiskStatus.CONFIRMED,
                           operator_only=True, review_after_s=None),
}

CONTACT_MONITOR = "mission-control-contact"


class IncidentState(str, Enum):
    CONTACT_LOST = "contact_lost"  # Messages stopped. Not a failure.
    CONFIRMED_DOWNED = "confirmed_downed"  # A stand-off observation saw it down.
    INCONCLUSIVE = "inconclusive"  # An investigation looked and could not tell.
    CONTACT_RESTORED = "contact_restored"  # Talking again, awaiting clearance.
    RECOVERED = "recovered"  # An operator confirmed recovery and clearance.


@dataclass
class Incident:
    """One missing or downed UAV. `attempt_ids` are its attempts that were cut off."""
    id: str
    uav_id: str
    state: IncidentState
    opened_at_s: float
    last_region_id: str
    attempt_ids: tuple = ()
    risk_ids: list = field(default_factory=list)
    task_id: str | None = None  # The investigation task, if one was requested.
    reason: str = "contact lost; not declared failed"
    observation_ids: list = field(default_factory=list)
    in_contact: bool = False


@dataclass(frozen=True)
class StandOffObservation:
    """What an Investigator saw from its stand-off point.

    `outcome` is "downed" or "inconclusive". `region_id` is where the downed
    UAV was seen. `payload_ref` points at the producer's data, for example a
    mock range/bearing reading; it is not a localisation result.
    """
    id: str
    incident_id: str
    attempt_id: str
    observer_uav: str
    producer: str
    captured_at: Stamp
    outcome: str
    payload_ref: str
    region_id: str | None = None
    origin: EvidenceOrigin = EvidenceOrigin.OPERATIONAL


OUTCOMES = ("downed", "inconclusive")


@dataclass(frozen=True)
class OperatorConfirmation:
    """A recorded statement by an operator.

    Name an incident to confirm the UAV is recovered and its areas are clear;
    this lifts every keep-out of that incident and nothing else. Or name
    `risk_ids` that belong to no incident, for example a doorway checked by hand.
    """
    id: str
    operator_id: str
    confirmed_at: Stamp
    note: str
    incident_id: str | None = None
    risk_ids: tuple = ()


@dataclass(frozen=True)
class RiskReport:
    """A producer says a region is unsafe. `evidence_id` points at its own data."""
    rule: str
    region_id: str
    producer: str
    evidence_id: str
    observed_at: Stamp
    reason: str
    entity_id: str | None = None  # Affected UAV or object, if any.
    origin: EvidenceOrigin = EvidenceOrigin.OPERATIONAL


@dataclass(frozen=True)
class Clearance:
    """A producer says the area behind one risk is clear again."""
    risk_id: str
    region_id: str
    producer: str
    evidence_id: str
    observed_at: Stamp
    reason: str
    origin: EvidenceOrigin = EvidenceOrigin.OPERATIONAL


def risk_id_for(report: RiskReport) -> str:
    """The stable ID for a report. A different rule, source or UAV makes a separate risk."""
    return f"{report.rule}:{report.producer}:{report.entity_id or 'world'}:{report.region_id}"


class RiskRegister:
    """Risks, the keep-outs they cause and the history of each.

    There is one Risk and at most one OperatingConstraint per risk ID. Two
    risks on one doorway have two IDs and two keep-outs, so clearing one
    leaves the other in place. Events go to the scheduler's log, so there is
    one timeline for the run.
    """

    def __init__(self, scheduler, collaboration=None, authorised_operators=(),
                 clearance_max_age_s: float = 10.0) -> None:
        if clearance_max_age_s <= 0:
            raise RiskError("clearance_max_age_s must be positive seconds")
        self.scheduler = scheduler
        self.collaboration = collaboration  # Optional; stops retries after Abort/Complete.
        self.authorised_operators = frozenset(authorised_operators)
        self.clearance_max_age_s = clearance_max_age_s
        self.reviews: dict = {}      # Risk ID -> why it needs review.
        self.risks: dict = {}        # Risk ID -> latest Risk record.
        self.rules: dict = {}        # Risk ID -> rule name.
        self.constraints: dict = {}  # Risk ID -> active OperatingConstraint.
        self.history: dict = {}      # Risk ID -> list of event dicts, oldest first.
        self.incidents: dict = {}    # Incident ID -> Incident.
        self.risk_incident: dict = {}  # Risk ID -> incident ID, for incident risks.
        self.revision = 0
        if self.collaboration is not None:
            self.collaboration.incident_ids_at_closeout = self.unresolved_incident_ids

    def log(self, now: float, event: str, **details) -> None:
        self.scheduler.log(now, event, **details)

    def _record(self, risk_id: str, now: float, action: str, **details) -> None:
        """Keep the reason, evidence and source for one change to a risk."""
        entry = {"time_s": now, "action": action, **details}
        self.history.setdefault(risk_id, []).append(entry)
        self.log(now, "risk_" + action, risk=risk_id, **details)

    def _provenance(self, now: float) -> Provenance:
        self.revision += 1
        return Provenance("mission-control-risk", self.scheduler.stamp(now), self.revision)

    def _time_problem(self, stamp, now: float) -> str | None:
        if not isinstance(stamp, Stamp) or stamp.clock_id != self.scheduler.clock_id:
            return "evidence time is not on the run clock"
        if stamp.seconds > now:
            return "evidence time is later than receipt"
        return None

    # --- Opening (RISK-R1) ---

    def open_restriction(self, report: RiskReport, now: float) -> str:
        """Create or update one evidence-backed risk and its keep-out. Returns the result."""
        problem = self._report_problem(report, now)
        if problem:
            self.log(now, "risk_report_refused", rule=report.rule, region=report.region_id,
                     producer=report.producer, reason=problem)
            return "refused: " + problem
        risk_id = risk_id_for(report)
        old = self.risks.get(risk_id)
        if old is not None and report.observed_at.seconds < old.provenance.observed_at.seconds:
            self.log(now, "risk_report_ignored", risk=risk_id,
                     reason="older than the current assessment")
            return "ignored: older than the current assessment"
        if old is not None and report.evidence_id in old.evidence_ids:
            return "ignored: duplicate"
        rule = RULES[report.rule]
        source = Provenance(report.producer, report.observed_at, len(self.history.get(risk_id, ())) + 1)
        review_at = None
        if rule.review_after_s is not None:
            review_at = Stamp(report.observed_at.seconds + rule.review_after_s, self.scheduler.clock_id)
        evidence = (old.evidence_ids if old else ()) + (report.evidence_id,)
        self.risks[risk_id] = Risk(
            risk_id, rule.category, report.reason, rule.severity, None, rule.status, source,
            affected_region_ids=(report.region_id,),
            affected_entity_ids=(report.entity_id,) if report.entity_id else (),
            evidence_ids=evidence, review_at=review_at)
        self.rules[risk_id] = report.rule
        self.reviews.pop(risk_id, None)  # A new assessment answers any open review.
        action = "opened" if old is None or risk_id not in self.constraints else "updated"
        if risk_id not in self.constraints:
            self.constraints[risk_id] = OperatingConstraint(
                f"keep-out:{risk_id}", ConstraintKind.KEEP_OUT, self._provenance(now),
                self.scheduler.stamp(now), source_risk_id=risk_id, region_id=report.region_id)
        self._record(risk_id, now, action, region=report.region_id, reason=report.reason,
                     evidence=report.evidence_id, source=report.producer,
                     observed_at=report.observed_at.seconds,
                     constraint=self.constraints[risk_id].id)
        self.stop_affected_work(risk_id, now)
        return action

    def _report_problem(self, report: RiskReport, now: float) -> str | None:
        if not isinstance(report, RiskReport):
            raise RiskError("open_restriction needs a RiskReport")
        if report.rule not in RULES:
            return f"no rule for {report.rule}"
        for name in ("region_id", "producer", "evidence_id", "reason"):
            value = getattr(report, name)
            if not isinstance(value, str) or not value.strip():
                return f"{name} is missing"
        if report.origin != EvidenceOrigin.OPERATIONAL:
            return "evaluation-only evidence cannot open a live restriction"
        return self._time_problem(report.observed_at, now)

    # --- Active work (RISK-R3) ---

    def stop_affected_work(self, risk_id: str, now: float) -> list:
        """Ask every unresolved attempt that uses the closed region to stop.

        This goes through TaskScheduler.cancel, so the task keeps its owner
        until the executor confirms the stop and only then can be offered
        again. New work is kept out by the keep-out itself. Returns the
        attempt IDs asked to stop.
        """
        region = self.constraints[risk_id].region_id
        stopped = []
        for execution in self.scheduler.ledger:
            key = execution.proposal.key
            if execution.phase in TERMINAL or execution.phase == Phase.CANCEL_REQUESTED:
                continue
            if region not in self.scheduler.attempt_regions.get(key.assignment, ()):
                continue
            if execution.phase == Phase.RECONCILE:
                self.log(now, "risk_stop_waiting_for_contact", risk=risk_id, attempt=key.assignment,
                         uav=key.uav, reason="the attempt is out of contact; stop it on reconnect")
                continue
            retry = self.collaboration.may_retry() if self.collaboration else True
            self.scheduler.cancel(key.assignment, f"route closed by {risk_id}", now, retry=retry)
            stopped.append(key.assignment)
        return stopped

    # --- Incidents (RISK-R4) ---

    def open_incident(self, uav_id: str) -> Incident | None:
        """The UAV's incident that is not yet recovered, if any."""
        for incident in self.incidents.values():
            if incident.uav_id == uav_id and incident.state != IncidentState.RECOVERED:
                return incident
        return None

    def contact_lost(self, uav_id: str, last_region_id: str, now: float) -> str:
        """Open an incident for a UAV that stopped talking. Returns the incident ID.

        With a collaboration, its lose_contact marks the UAV's attempts for
        reconciliation. The UAV is not declared failed, and its last known
        region gets a suspected-occupancy keep-out so nobody flies into it.
        """
        current = self.open_incident(uav_id)
        if current is not None and not current.in_contact:
            self.log(now, "incident_ignored", incident=current.id, uav=uav_id,
                     reason="an incident is already open for this UAV")
            return current.id
        if self.collaboration is not None:
            self.collaboration.lose_contact(uav_id, now)
        else:
            self._mark_unreconciled(uav_id, now)
        attempts = tuple(e.proposal.key.assignment for e in self.scheduler.ledger
                         if e.proposal.key.uav == uav_id and e.phase == Phase.RECONCILE)
        if current is None:
            incident = Incident(f"incident-{uav_id}-{len(self.incidents) + 1}", uav_id,
                                IncidentState.CONTACT_LOST, now, last_region_id, attempts)
            self.incidents[incident.id] = incident
            self.log(now, "incident_opened", incident=incident.id, uav=uav_id, state=incident.state.value,
                     last_region=last_region_id, attempts=list(attempts), reason=incident.reason)
        else:
            incident = current
            incident.in_contact = False
            incident.last_region_id = last_region_id
            incident.attempt_ids = tuple(dict.fromkeys(incident.attempt_ids + attempts))
            if incident.state == IncidentState.CONTACT_RESTORED:
                self._set_state(incident, IncidentState.CONTACT_LOST, "contact lost again", now)
        report = RiskReport("lost_contact", last_region_id, CONTACT_MONITOR,
                            f"contact-gap:{uav_id}:{now}", self.scheduler.stamp(now),
                            f"contact with {uav_id} lost; it may still be in {last_region_id}",
                            entity_id=uav_id)
        self._open_for_incident(incident, report, now)
        return incident.id

    def _mark_unreconciled(self, uav_id: str, now: float) -> None:
        """Without a collaboration, do what its lose_contact does to the attempts."""
        ledger = list(self.scheduler.ledger)
        for index, execution in enumerate(ledger):
            if execution.proposal.key.uav == uav_id and execution.phase not in TERMINAL:
                ledger[index] = lose_contact(execution)
                self.log(now, "attempt_unreconciled", uav=uav_id,
                         attempt=execution.proposal.key.assignment, phase_before=execution.phase.value)
        self.scheduler.ledger = tuple(ledger)

    def _open_for_incident(self, incident: Incident, report: RiskReport, now: float) -> None:
        risk_id = risk_id_for(report)
        self.risk_incident[risk_id] = incident.id
        if self.open_restriction(report, now) in ("opened", "updated") and risk_id not in incident.risk_ids:
            incident.risk_ids.append(risk_id)

    def contact_restored(self, uav_id: str, now: float, running_attempt: str | None = None,
                         buffered=()) -> list:
        """Restore contact. The UAV's keep-outs still need operator clearance.

        Returns the collaboration's results for any buffered items.
        """
        results = []
        if self.collaboration is not None:
            results = self.collaboration.reconnect(uav_id, now, running_attempt, buffered)
        incident = self.open_incident(uav_id)
        if incident is not None:
            incident.in_contact = True
        if incident is not None and incident.state == IncidentState.CONFIRMED_DOWNED:
            self.log(now, "incident_contact_restored", incident=incident.id, uav=uav_id,
                     reason="seen down; an operator must confirm recovery")
        elif incident is not None:
            self._set_state(incident, IncidentState.CONTACT_RESTORED,
                            "contact restored; awaiting operator clearance", now)
            if incident.task_id is not None:
                self.scheduler.withdraw(incident.task_id, f"{uav_id} is back in contact", now)
        # A resumed attempt may now be inside a keep-out.
        for risk_id in sorted(self.constraints):
            self.stop_affected_work(risk_id, now)
        return results

    def _set_state(self, incident: Incident, state: IncidentState, reason: str, now: float,
                   **details) -> None:
        incident.state = state
        incident.reason = reason
        self.log(now, "incident_" + state.value, incident=incident.id, uav=incident.uav_id,
                 reason=reason, **details)

    # --- Investigation (RISK-R5) ---

    def request_investigation(self, incident_id: str, standoff_region_id: str, viewpoint_id: str,
                              now: float, priority: int = 0, max_attempts: int = 1) -> str:
        """Ask for an Investigator to look from a stand-off point. Returns the task ID or a refusal.

        The task goes to the scheduler, which only offers it to a UAV with the
        stand-off observation routine's capabilities and a valid route that
        avoids every keep-out, including the suspected area itself.
        """
        incident = self.incidents.get(incident_id)
        problem = None
        if incident is None:
            problem = "unknown incident"
        elif incident.state == IncidentState.RECOVERED:
            problem = "incident is already recovered"
        elif incident.state == IncidentState.CONTACT_RESTORED:
            problem = "contact is restored; awaiting operator clearance"
        elif standoff_region_id in self.blocked_routes():
            problem = f"stand-off point {standoff_region_id} is inside a keep-out"
        elif incident.task_id is not None:
            entry = self.scheduler.tasks[incident.task_id]
            if entry.task.status not in FINISHED:
                problem = f"investigation {incident.task_id} is already open"
        if problem:
            self.log(now, "investigation_refused", incident=incident_id, reason=problem)
            return "refused: " + problem
        number = sum(1 for task_id in self.scheduler.tasks if task_id.startswith(f"investigate-{incident_id}"))
        task_id = f"investigate-{incident_id}" + (f"-{number + 1}" if number else "")
        task = Task(
            id=task_id, kind=TaskKind.INVESTIGATE_UAV,
            goal=Goal(region_id=standoff_region_id, target_id=incident.uav_id, viewpoint_ids=(viewpoint_id,)),
            priority=priority, required_capabilities=frozenset(), preconditions=(), ongoing_guards=(),
            completion_criteria=(Condition(f"{task_id}-observed", CheckKind.INCIDENT_OBSERVED, task_id),),
            created=Provenance("mission-control-risk", self.scheduler.stamp(now), 1),
            max_attempts=max_attempts)
        self.scheduler.add_task(task, now)
        incident.task_id = task_id
        self.log(now, "investigation_requested", incident=incident_id, task=task_id,
                 standoff_region=standoff_region_id, viewpoint=viewpoint_id)
        return task_id

    def note_waiting_investigations(self, now: float) -> None:
        """After a scheduling round, show why an incident still has no Investigator."""
        for incident_id in sorted(self.incidents):
            incident = self.incidents[incident_id]
            if incident.state in (IncidentState.CONTACT_RESTORED, IncidentState.RECOVERED):
                continue
            if incident.task_id is None:
                continue
            if self.scheduler.active_attempt(task_id=incident.task_id) is not None:
                continue
            entry = self.scheduler.tasks[incident.task_id]
            reason = entry.reason
            uav_reasons = self._latest_deferral(incident.task_id)
            if uav_reasons:
                reason += " (" + "; ".join(f"{u}: {r}" for u, r in sorted(uav_reasons.items())) + ")"
            incident.reason = f"no investigation running: {reason}"
            self.log(now, "incident_unresolved", incident=incident_id, task=incident.task_id,
                     state=incident.state.value, reason=reason)

    def _latest_deferral(self, task_id: str) -> dict:
        for event in reversed(self.scheduler.events):
            if event["event"] == "task_deferred" and event.get("task") == task_id:
                return event.get("uavs", {})
        return {}

    def observe_incident(self, observation: StandOffObservation, now: float) -> str:
        """Use one stand-off observation. Returns the result.

        "downed" confirms the incident and closes the region where the UAV was
        seen. "inconclusive" keeps the incident open. Either way the existing
        keep-outs stay. The observation is also the attempt's completion
        evidence: true for "downed", false for "inconclusive".
        """
        problem = self._observation_problem(observation, now)
        if problem:
            self.log(now, "incident_observation_refused", incident=observation.incident_id,
                     observation=observation.id, reason=problem)
            return "refused: " + problem
        incident = self.incidents[observation.incident_id]
        downed = observation.outcome == "downed"
        recorded = self.scheduler.record_evidence(
            observation.attempt_id, FactKind.INCIDENT_OBSERVED, BooleanValue(downed),
            observation.producer, observation.captured_at.seconds, now)
        if recorded != "recorded":
            self.log(now, "incident_observation_refused", incident=incident.id,
                     observation=observation.id, reason=recorded)
            return recorded
        incident.observation_ids.append(observation.id)
        details = {"observation": observation.id, "observer": observation.observer_uav,
                   "payload": observation.payload_ref}
        if not downed:
            self._set_state(incident, IncidentState.INCONCLUSIVE,
                            "stand-off observation was inconclusive; keep-outs stay", now, **details)
            return "inconclusive"
        self._set_state(incident, IncidentState.CONFIRMED_DOWNED,
                        f"seen down in {observation.region_id}", now, **details)
        report = RiskReport("downed_uav", observation.region_id, observation.producer, observation.id,
                            observation.captured_at, f"{incident.uav_id} seen down in {observation.region_id}",
                            entity_id=incident.uav_id)
        self._open_for_incident(incident, report, now)
        self.log(now, "recovery_requested", incident=incident.id, uav=incident.uav_id,
                 region=observation.region_id, note="physical recovery is done by an operator")
        return "confirmed_downed"

    def _observation_problem(self, observation: StandOffObservation, now: float) -> str | None:
        if not isinstance(observation, StandOffObservation):
            raise RiskError("observe_incident needs a StandOffObservation")
        incident = self.incidents.get(observation.incident_id)
        if incident is None:
            return "unknown incident"
        if incident.state == IncidentState.RECOVERED:
            return "incident is already recovered"
        index = self.scheduler.find_attempt(observation.attempt_id)
        if index is None:
            return "unknown attempt"
        execution = self.scheduler.ledger[index]
        key = execution.proposal.key
        if key.task != incident.task_id:
            return f"{observation.attempt_id} is not this incident's investigation"
        if execution.phase != Phase.APPLIED:
            return f"attempt is {execution.phase.value}, not running"
        if observation.observer_uav != key.uav:
            return f"{observation.observer_uav} is not running {observation.attempt_id}"
        if observation.origin != EvidenceOrigin.OPERATIONAL:
            return "evaluation-only evidence cannot confirm an incident"
        if observation.outcome not in OUTCOMES:
            return f"outcome must be one of {OUTCOMES}"
        if incident.state == IncidentState.CONFIRMED_DOWNED and observation.outcome == "inconclusive":
            return "incident is already confirmed downed"
        if observation.outcome == "downed" and not observation.region_id:
            return "a downed outcome must name the region where the UAV was seen"
        problem = self._time_problem(observation.captured_at, now)
        if problem:
            return problem
        if observation.captured_at.seconds < execution.applied_at.seconds:
            return "captured before the investigation started"
        return None

    # --- Clearing (RISK-R2) ---

    def clear_restriction(self, clearance: Clearance, now: float) -> str:
        """Remove one risk's keep-out after checking the clearance evidence.

        Only that risk's keep-out is removed. Other risks on the same region
        stay active.
        """
        if not isinstance(clearance, Clearance):
            raise RiskError("clear_restriction needs a Clearance")
        risk_id = clearance.risk_id
        problem = self._clearance_problem(clearance, now)
        details = {"evidence": clearance.evidence_id, "source": clearance.producer,
                   "observed_at": getattr(clearance.observed_at, "seconds", None)}
        if problem:
            if risk_id in self.risks:
                self._record(risk_id, now, "clearance_refused", reason=problem, **details)
            else:
                self.log(now, "risk_clearance_refused", risk=risk_id, reason=problem, **details)
            return "refused: " + problem
        self._lift(risk_id, clearance.producer, clearance.observed_at, clearance.evidence_id,
                   clearance.reason, now)
        return "cleared"

    def _lift(self, risk_id: str, source_name: str, observed_at: Stamp, evidence_id: str,
              reason: str, now: float) -> None:
        """Mark one risk cleared and remove only its keep-out."""
        risk = self.risks[risk_id]
        source = Provenance(source_name, observed_at, risk.provenance.revision + 1)
        self.risks[risk_id] = replace(risk, status=RiskStatus.CLEARED, provenance=source,
                                      evidence_ids=risk.evidence_ids + (evidence_id,))
        constraint = self.constraints.pop(risk_id)
        self.reviews.pop(risk_id, None)
        region = constraint.region_id
        self._record(risk_id, now, "cleared", region=region, reason=reason, constraint=constraint.id,
                     evidence=evidence_id, source=source_name, observed_at=observed_at.seconds,
                     still_blocked_by=self.blocked_routes().get(region, []))

    def _clearance_problem(self, clearance: Clearance, now: float) -> str | None:
        risk = self.risks.get(clearance.risk_id)
        if risk is None:
            return "unknown risk"
        if clearance.risk_id not in self.constraints:
            return "risk is not active"
        if clearance.region_id not in risk.affected_region_ids:
            return f"evidence is for {clearance.region_id}, not {risk.affected_region_ids[0]}"
        if clearance.origin != EvidenceOrigin.OPERATIONAL:
            return "evaluation-only evidence cannot clear a live restriction"
        if RULES[self.rules[clearance.risk_id]].operator_only:
            return "only an authorised operator can clear this risk"
        if clearance.producer != risk.provenance.producer:
            return f"{clearance.producer} did not report this risk ({risk.provenance.producer} did)"
        problem = self._time_problem(clearance.observed_at, now)
        if problem:
            return problem
        if clearance.observed_at.seconds <= risk.provenance.observed_at.seconds:
            return "evidence is not newer than the risk assessment"
        evidence_age = now - clearance.observed_at.seconds
        if evidence_age > self.clearance_max_age_s:
            self._request_review(clearance.risk_id, "clearance evidence expired", now)
            return (f"evidence is {evidence_age:.1f} s old (limit {self.clearance_max_age_s:.1f} s); "
                    "review needed")
        return None

    # --- Review (RISK-R6) ---

    def _request_review(self, risk_id: str, reason: str, now: float) -> None:
        if self.reviews.get(risk_id) == reason:
            return
        self.reviews[risk_id] = reason
        self._record(risk_id, now, "review_needed", reason=reason,
                     note="the keep-out stays until new evidence or an operator clears it")

    def check_reviews(self, now: float) -> list:
        """Flag active risks whose assessment is past its review time. Nothing is cleared."""
        due = []
        for risk_id in sorted(self.constraints):
            review_at = self.risks[risk_id].review_at
            if review_at is not None and review_at.seconds <= now:
                self._request_review(risk_id, f"assessment due for review at {review_at.seconds:.1f} s", now)
                due.append(risk_id)
        return due

    # --- Operator confirmation (RISK-R6, RISK-R7) ---

    def confirm_by_operator(self, confirmation: OperatorConfirmation, now: float) -> str:
        """Lift keep-outs on an authorised operator's recorded word. All or nothing.

        With an incident, the incident becomes recovered and its cut-off
        attempts are closed, so their tasks can be offered again.
        """
        if not isinstance(confirmation, OperatorConfirmation):
            raise RiskError("confirm_by_operator needs an OperatorConfirmation")
        problem, risk_ids = self._confirmation_problem(confirmation, now)
        if problem:
            self.log(now, "operator_confirmation_refused", confirmation=confirmation.id,
                     operator=confirmation.operator_id, incident=confirmation.incident_id,
                     reason=problem)
            for risk_id in risk_ids:
                self._record(risk_id, now, "clearance_refused", reason=problem,
                             evidence=confirmation.id, source=confirmation.operator_id)
            return "refused: " + problem
        for risk_id in risk_ids:
            self._lift(risk_id, confirmation.operator_id, confirmation.confirmed_at,
                       confirmation.id, confirmation.note, now)
        self.log(now, "operator_confirmation_recorded", confirmation=confirmation.id,
                 operator=confirmation.operator_id, incident=confirmation.incident_id,
                 risks=risk_ids, note=confirmation.note)
        if confirmation.incident_id is not None:
            self._recover(self.incidents[confirmation.incident_id], confirmation, now)
        return "confirmed"

    def _confirmation_problem(self, confirmation: OperatorConfirmation, now: float) -> tuple:
        """Return (problem or None, risk IDs it would lift)."""
        if confirmation.operator_id not in self.authorised_operators:
            return f"{confirmation.operator_id} is not an authorised operator", []
        problem = self._time_problem(confirmation.confirmed_at, now)
        if problem:
            return problem, []
        if (confirmation.incident_id is None) == (not confirmation.risk_ids):
            return "name either an incident or risks without an incident", []
        if confirmation.incident_id is not None:
            incident = self.incidents.get(confirmation.incident_id)
            if incident is None:
                return f"unknown incident {confirmation.incident_id}", []
            if incident.state == IncidentState.RECOVERED:
                return f"{incident.id} is already recovered", []
            risk_ids = [r for r in incident.risk_ids if r in self.constraints]
        else:
            risk_ids = list(confirmation.risk_ids)
            if len(set(risk_ids)) != len(risk_ids):
                return "confirmation contains duplicate risk IDs", []
            for risk_id in risk_ids:
                if risk_id not in self.constraints:
                    return f"{risk_id} is not an active risk", []
                if risk_id in self.risk_incident:
                    return f"{risk_id} belongs to {self.risk_incident[risk_id]}; confirm that incident", []
        for risk_id in risk_ids:
            if confirmation.confirmed_at.seconds <= self.risks[risk_id].provenance.observed_at.seconds:
                return f"confirmation is not newer than the assessment of {risk_id}", risk_ids
        return None, risk_ids

    def _recover(self, incident: Incident, confirmation: OperatorConfirmation, now: float) -> None:
        self._set_state(incident, IncidentState.RECOVERED,
                        f"operator {confirmation.operator_id} confirmed recovery ({confirmation.id})", now)
        retry = self.collaboration.may_retry() if self.collaboration else True
        for attempt_id in incident.attempt_ids:
            self.scheduler.resolve_unreconciled(
                attempt_id, f"operator confirmed {incident.uav_id} stopped ({confirmation.id})", now, retry)
        if incident.task_id is not None:
            self.scheduler.withdraw(incident.task_id, f"{incident.id} recovered", now)

    # --- Closeout (RISK-R7) ---

    def unresolved_incidents(self) -> list:
        return [i for _, i in sorted(self.incidents.items()) if i.state != IncidentState.RECOVERED]

    def unresolved_incident_ids(self) -> list:
        return [incident.id for incident in self.unresolved_incidents()]

    def closeout_report(self, now: float) -> list:
        """Search progress and recovery outcome, reported side by side. Returns text lines."""
        tasks = [e for e in self.scheduler.tasks.values() if e.task.kind != TaskKind.INVESTIGATE_UAV]
        done = sum(1 for e in tasks if e.task.status == TaskStatus.COMPLETED)
        lines = [f"search: {done} of {len(tasks)} search task(s) completed"]
        if self.collaboration is not None:
            lines.append(f"search: objective met by {self.collaboration.objective_met_by or 'nothing'}")
        unresolved = self.unresolved_incidents()
        for incident in unresolved:
            lines.append(f"UNRESOLVED incident {incident.id}: {incident.uav_id} {incident.state.value}, "
                         f"{incident.reason}")
        recovered = [i.id for _, i in sorted(self.incidents.items()) if i.state == IncidentState.RECOVERED]
        if recovered:
            lines.append("recovered incidents: " + ", ".join(recovered))
        for region, risk_ids in sorted(self.blocked_routes().items()):
            lines.append(f"still blocked: {region} by {', '.join(risk_ids)}")
        self.log(now, "risk_closeout", unresolved_incidents=[i.id for i in unresolved],
                 recovered_incidents=recovered, blocked=self.blocked_routes())
        return lines

    # --- Combined view (RISK-R2) ---

    def active_constraints(self) -> tuple:
        """Every active keep-out, for TaskScheduler.schedule."""
        return tuple(self.constraints[risk_id] for risk_id in sorted(self.constraints))

    def blocked_routes(self) -> dict:
        """Region ID -> sorted IDs of every active risk that closes it."""
        blocked: dict = {}
        for risk_id in sorted(self.constraints):
            blocked.setdefault(self.constraints[risk_id].region_id, []).append(risk_id)
        return blocked

    def summary(self) -> list:
        lines = []
        for risk_id in sorted(self.risks):
            risk = self.risks[risk_id]
            state = "active" if risk_id in self.constraints else "lifted"
            lines.append(f"risk {risk_id}: {risk.status.value}, keep-out {state}, "
                         f"evidence {', '.join(risk.evidence_ids)}")
        for region, risk_ids in sorted(self.blocked_routes().items()):
            lines.append(f"region {region} blocked by {len(risk_ids)} risk(s): {', '.join(risk_ids)}")
        return lines
