# Role assignment

Run from the repository root:

```sh
python3 role_assignment_example.py
python3 -m unittest test_role_assignment -v
```

The example runs the same mock search twice, once with fixed roles and once with the dynamic rule, and prints every role request and applied change with its reason. Nothing connects to ROS or a real UAV.

`role_assignment.py` decides whether each free UAV should be offered Explorer or Finder work. `task_assignment.py` still picks the task, checks eligibility and owns the attempt through `coordination_kernel.py`. The role code does not create tasks, plan routes or detect targets.

## What goes in

| Input | From | Record |
| --- | --- | --- |
| Waiting tasks | The task scheduler's queue | `Task` in `TaskScheduler.tasks` |
| Unresolved attempts | The kernel ledger | `Execution` in `TaskScheduler.ledger` |
| UAV status | Fleet status | `UAV` |
| Routes and travel cost | Route planner | `RouteResult` |
| Speed and altitude restrictions | Existing restrictions | `OperatingConstraint` (`max_speed`, `altitude_band`) |
| Role and behaviour settings | Configuration (lab values) | `RoleProfile`, `BehaviourProfile`, `RoleRules` |
| Executor reports | Flight executor (mock here) | kernel `Report` |

## Rules

- **Fixed roles.** `RoleRules("fixed", {...})` gives each UAV its configured role every round. A UAV without an entry is offered no Explorer or Finder work.
- **Dynamic rule.** Verification tasks always need a Finder. Room inspections need Finders only when the number waiting reaches `inspection_backlog`, or when no reachable frontier is left. Finders are picked by lowest travel cost to a waiting Finder task, plus `switch_penalty_s` if the UAV's applied role is something else. Every other free UAV explores.
- **Explorer reserve.** With `reserve_explorer`, one free UAV stays Explorer when a frontier task has a valid route and no Explorer attempt is running.
- **Task boundaries.** A UAV with an unresolved attempt keeps its role. This includes an attempt that was asked to stop but has not confirmed a quiescent stop. The `role_held` event says which attempt is blocking the change.
- **Requested and applied roles.** A role sent with a proposed attempt is a request (`role_requested`). It becomes the applied role (`role_applied`) only when the kernel accepts an `applied` report for that attempt. A rejected, failed or cancelled attempt that never applied closes the request (`role_request_closed`) and the applied role stays as it was. A refused report changes nothing. A late `applied` report after a cancel request is recorded as applied, but the UAV is still held until the stop is confirmed.
- **Behaviour limits.** Each role's behaviour profile is combined with the scheduler's executor limits and the active global speed and altitude restrictions, using the kernel's `compose_limits`. The lower speed and the overlap of the altitude bands are used. An empty overlap, a different altitude frame, a regional speed or altitude restriction, a restriction on another clock, or a behaviour whose routine is not registered refuses the role for that round (`role_refused`). Keep-out and reservation checks stay in the scheduler.
- **Switch penalty and switch delay are different.** `switch_penalty_s` only changes which UAV is picked as Finder. The example's mock executor adds a separate simulated delay before it reports `applied` for a role change.
- **Unsupported roles.** Identifier and Localiser have no routine and are refused. Investigator tasks are left to the scheduler's fixed task-to-role table; choosing when to investigate is not part of this feature.

## Limits

- All inputs are mocks. There is no executor that reports role or routine changes, so the applied role is only as good as the mock `applied` report.
- Only speed, altitude band and clearance reach the proposal. Observation dwell, pose age and position spread in `BehaviourProfile` are not applied.
- The Finder behaviour uses one speed for room inspection and verification. The lab values (0.6 m/s Explorer, 0.3 m/s Finder, 0.5–1.5 m altitude) are fixtures, not tuned flight values.
- The backlog is the number of waiting room-inspection tasks given to the scheduler. It does not read room coverage from the shared map.
- The timings in the example are mock values. The dynamic rule finished sooner in this fixture, but that is not a general result.
