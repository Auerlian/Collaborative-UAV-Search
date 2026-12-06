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
- **Dynamic rule.** Count work only if at least one free UAV passes the task, route, profile and restriction checks. Routine inspections become eligible when the backlog reaches `inspection_backlog` or no frontier can be assigned. Below that threshold, a UAV chosen for verification is offered verification work only. Rank eligible Finders by travel cost plus `switch_penalty_s` when switching from another applied role.
- **Explorer reserve.** With `reserve_explorer`, keep a free UAV that can actually take a frontier when no Explorer attempt is already planned or running.
- **Task boundaries.** A UAV with an unresolved attempt keeps its role. This includes an attempt that was asked to stop but has not confirmed a quiescent stop. The `role_held` event says which attempt is blocking the change.
- **Requested and applied roles.** A role sent with a proposed attempt is a request (`role_requested`). It becomes the applied role (`role_applied`) only when the kernel accepts an `applied` report for that attempt. A rejected, failed or cancelled attempt that never applied closes the request (`role_request_closed`) and the applied role stays as it was. A refused report changes nothing. A late `applied` report after a cancel request is recorded as applied, but the UAV is still held until the stop is confirmed.
- **Behaviour limits.** Each role's behaviour profile is combined with the scheduler's executor limits and the active global speed and altitude restrictions, using the kernel's `compose_limits`. The lower speed and the overlap of the altitude bands are used. An empty overlap, a different altitude frame, a regional speed or altitude restriction, a restriction on another clock, or a behaviour whose routine differs from the chosen task's routine prevents that proposal. The role profile must allow the task type and the UAV must have the profile's required capabilities. Keep-out and reservation checks stay in the scheduler.
- **Switch penalty and switch delay are different.** `switch_penalty_s` only changes which UAV is picked as Finder. The example's mock executor adds a separate simulated delay before it reports `applied` for a role change.
- **Unsupported roles.** Identifier and Localiser have no routine and are refused. The scheduler's existing task-to-role table still assigns Investigator tasks. Those proposals use the executor's limits tightened by the same active restrictions.

## Limits

- All inputs are mocks. There is no executor that reports role or routine changes, so the applied role is only as good as the mock `applied` report.
- Only speed, altitude band and clearance reach the proposal. Observation dwell, pose age and position spread in `BehaviourProfile` are not applied.
- The room inspection and verification behaviours use separate routines with the same mock speed. The lab values (0.6 m/s Explorer, 0.3 m/s Finder, 0.5–1.5 m altitude) are fixtures, not tuned flight values.
- The backlog counts reachable room-inspection tasks in the scheduler queue. The task producer supplies those tasks based on coverage.
- The timings in the example are mock values. The dynamic rule finished sooner in this fixture, but that is not a general result.
