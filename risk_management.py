"""Evidence-backed restrictions for mission control.

Local Python only. Risk reports and clearance evidence come from their owners
(mapping, perception, an operator); the example and tests use labelled mocks.
Times are seconds on the scheduler's run clock. See RISK_MANAGEMENT.md.
"""
from __future__ import annotations

from dataclasses import dataclass, replace

from coordination_kernel import TERMINAL, Phase
from mission_models import (
    ConstraintKind, EvidenceOrigin, OperatingConstraint, Provenance, Risk, RiskSeverity, RiskStatus,
    Stamp,
)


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


RULES = {
    "blocked_doorway": RiskRule("route-obstruction", RiskSeverity.HIGH, RiskStatus.CONFIRMED,
                                operator_only=False, review_after_s=60.0),
}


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


class RiskRegister:
    """Risks, the keep-outs they cause and the history of each.

    There is one Risk and at most one OperatingConstraint per risk ID. Two
    risks on one doorway have two IDs and two keep-outs, so clearing one
    leaves the other in place. Events go to the scheduler's log, so there is
    one timeline for the run.
    """

    def __init__(self, scheduler, collaboration=None) -> None:
        self.scheduler = scheduler
        self.collaboration = collaboration  # Optional; stops retries after Abort/Complete.
        self.risks: dict = {}        # Risk ID -> latest Risk record.
        self.rules: dict = {}        # Risk ID -> rule name.
        self.constraints: dict = {}  # Risk ID -> active OperatingConstraint.
        self.history: dict = {}      # Risk ID -> list of event dicts, oldest first.
        self.revision = 0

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
        risk_id = f"{report.rule}:{report.producer}:{report.entity_id or 'world'}:{report.region_id}"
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
        risk = self.risks[risk_id]
        source = Provenance(clearance.producer, clearance.observed_at, risk.provenance.revision + 1)
        self.risks[risk_id] = replace(risk, status=RiskStatus.CLEARED, provenance=source,
                                      evidence_ids=risk.evidence_ids + (clearance.evidence_id,))
        constraint = self.constraints.pop(risk_id)
        still = self.blocked_routes().get(clearance.region_id, [])
        self._record(risk_id, now, "cleared", region=clearance.region_id, reason=clearance.reason,
                     constraint=constraint.id, still_blocked_by=still, **details)
        return "cleared"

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
        return None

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
