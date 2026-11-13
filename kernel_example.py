"""Deterministic Explorer/Finder protocol mocks; no ROS, flight or perception."""
from __future__ import annotations

from dataclasses import replace

from coordination_kernel import (
    Authority, BooleanValue, CapabilitiesValue, Execution, ExecutionKey, Fact,
    FactKey, FactKind, FactStore, HasCapabilities, IsTrue, MapRef, MotionLimits,
    Phase, Proposal, Refused, Report, ReportKind, RoutineContract, Rule, Update, ViewsInclude,
    ViewsValue, compose_limits, lose_contact, reduce_report, reduce_update,
    request_cancel, reserve_execution,
)
from mission_models import AltitudeBand, Capability, RoleKind, Stamp, TaskKind


MAP = MapRef("mock-map", 1, "map")
RUN = "fixture-run"
CAPABILITIES = frozenset({Capability.WAYPOINT_FLIGHT, Capability.RGB_INSPECTION})
# Arbitrary fixture configuration; not validated flight settings.
MOCK_HARD_LIMITS = MotionLimits(.3, AltitudeBand(.5, 1.5, "map"), .4)
ROUTINES = (
    RoutineContract("mock-frontier-visit", 1, frozenset({TaskKind.EXPLORE_FRONTIER}),
                    frozenset({Capability.WAYPOINT_FLIGHT})),
    RoutineContract("mock-inspect-views", 1, frozenset({TaskKind.SEARCH_ROOM}), CAPABILITIES),
)


def stamp(seconds: float) -> Stamp:
    return Stamp(seconds, "simulation:fixture-epoch")


def proposal(uav: str = "uav-1", task: str = "task-1", assignment: str = "attempt-1",
             role: RoleKind = RoleKind.EXPLORER) -> Proposal:
    routine = ROUTINES[0 if role == RoleKind.EXPLORER else 1]
    key = ExecutionKey(RUN, "coordinator-boot-1", "executor-boot-1", uav,
                       task, assignment, 1, 1)
    capability = Rule("equipped", FactKey(FactKind.CAPABILITIES, uav),
                      HasCapabilities(routine.capabilities), 5, False)
    route = Rule("route", FactKey(FactKind.ROUTE_VALID, task), IsTrue(), 5, True)
    if role == RoleKind.EXPLORER:
        done = Rule("complete", FactKey(FactKind.FRONTIER_DONE, task), IsTrue(), 5, True)
    else:
        done = Rule("complete", FactKey(FactKind.VIEWS_DONE, task),
                    ViewsInclude(frozenset({"view-a", "view-b"})), 5, True)
    # Every number here is an arbitrary fixture, not an agreed flight limit.
    requested = MotionLimits(.6, AltitudeBand(.8, 1.2, "map"), .2)
    return Proposal(key, role, next(iter(routine.task_kinds)), routine, capability,
                    route, (done,), MAP, compose_limits(requested, MOCK_HARD_LIMITS), stamp(10), stamp(20))


def fixture_store(proposals: tuple[Proposal, ...]) -> FactStore:
    """Producer labels are test doubles, not claims of teammate implementations."""
    authorities = {}
    for p in proposals:
        for key, producer in ((p.capability_rule.key, "mock-executor"),
                              (p.route_rule.key, "mock-executor"),
                              (p.completion[0].key, "mock-search-evidence")):
            authorities[key] = Authority(key, producer, "producer-boot-1",
                                         f"{key.kind.value}:{key.subject}")
    return FactStore(RUN, tuple(authorities.values()))


def publish(store: FactStore, key: FactKey, value, at: float = 10,
            execution: ExecutionKey | None = None, map_ref: MapRef | None = MAP) -> FactStore:
    authority = next(a for a in store.authorities if a.key == key)
    sequence = 1 + sum(x.update.stream_key == (authority.producer, authority.boot, authority.stream)
                       for x in store.journal)
    fact = Fact(f"{authority.stream}:{sequence}", key, value, stamp(at), map_ref, execution)
    event = Update(
        RUN, authority.producer, authority.boot, authority.stream, sequence, fact)
    # Separate local receipt clock from simulation evidence time.
    return reduce_update(store, event, Stamp(len(store.journal) + 1, "receiver:boot-1"))


def ready(store: FactStore, p: Proposal) -> FactStore:
    store = publish(store, p.capability_rule.key, CapabilitiesValue(CAPABILITIES), map_ref=None)
    return publish(store, p.route_rule.key, BooleanValue(True), execution=p.key)


def report(execution: Execution, kind: ReportKind, at: float,
           store: FactStore, quiescent: bool = False) -> Execution:
    # This check stands in for a local executor manifest, not a real executor.
    if kind in (ReportKind.ACCEPTED, ReportKind.APPLIED):
        if execution.proposal.routine not in ROUTINES:
            raise Refused("Mock executor does not implement this routine/version")
        if compose_limits(execution.proposal.limits, MOCK_HARD_LIMITS) != execution.proposal.limits:
            raise Refused("Proposal violates the mock executor's hard envelope")
    event = Report(execution.proposal.key, len(execution.reports) + 1, kind, stamp(at), quiescent)
    return reduce_report(execution, event, store, stamp(at), MAP)


def main() -> None:
    first = proposal()
    second = proposal("uav-2", "task-2", "attempt-2", RoleKind.FINDER)
    third = proposal("uav-3", "task-3", "attempt-3")
    switched = proposal("uav-1", "task-4", "attempt-4", RoleKind.FINDER)
    reassigned = proposal("uav-3", "task-1", "attempt-5")
    store = fixture_store((first, second, third, switched, reassigned))
    ledger = ()
    for p in (first, second, third):
        store = ready(store, p)
        ledger = reserve_execution(ledger, p)
    workers = list(ledger)
    for i, worker in enumerate(workers):
        worker = report(worker, ReportKind.ACCEPTED, 10.1, store)
        assert worker.applied_at is None
        workers[i] = report(worker, ReportKind.APPLIED, 10.2, store)
    print("Three mock workers applied policies only after separate acceptance and application.")

    workers[0] = request_cancel(workers[0])
    try:
        reserve_execution(tuple(workers), switched)
    except Refused:
        print("Role replacement refused while cancellation remains unresolved.")
    else:
        raise AssertionError("Cancellation barrier was bypassed")
    workers[0] = report(workers[0], ReportKind.CANCELLED, 10.3, store, quiescent=True)
    store = ready(store, switched)
    workers = list(reserve_execution(tuple(workers), switched))
    workers[-1] = report(workers[-1], ReportKind.ACCEPTED, 10.4, store)
    workers[-1] = report(workers[-1], ReportKind.APPLIED, 10.5, store)
    store = publish(store, switched.completion[0].key, ViewsValue(frozenset({"view-a", "view-b"})),
                    at=11, execution=switched.key)
    workers[-1] = report(workers[-1], ReportKind.SUCCEEDED, 11.1, store, quiescent=True)
    print("UAV 1 switched Explorer -> Finder; both required mock viewpoints proved completion.")

    # Finish UAV 3's distinct task before assigning UAV 1's cancelled work to it.
    store = publish(store, third.completion[0].key, BooleanValue(True), at=11, execution=third.key)
    workers[2] = report(workers[2], ReportKind.SUCCEEDED, 11.2, store, quiescent=True)
    store = ready(store, reassigned)
    workers = list(reserve_execution(tuple(workers), reassigned))
    workers[-1] = report(workers[-1], ReportKind.ACCEPTED, 11.3, store)
    workers[-1] = report(workers[-1], ReportKind.APPLIED, 11.4, store)
    print("Cancelled Explorer work reassigned to now-idle UAV 3 under a new attempt key.")

    workers[1] = lose_contact(workers[1])
    try:
        reserve_execution(tuple(workers), replace(second, key=replace(second.key, assignment="retry-2")))
    except Refused:
        print("Lost contact retains execution ownership; reconnection must reconcile explicitly.")
    else:
        raise AssertionError("Communication loss released ownership")
    assert workers[1].phase == Phase.RECONCILE
    print("No flight, geometry, target detection or physical clearance was tested.")


if __name__ == "__main__":
    main()
