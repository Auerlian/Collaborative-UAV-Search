# Task assignment
Run from the repository root:
```sh
python3 task_assignment_example.py
python3 -m unittest test_task_assignment -v
```
The example offers two tasks to three mock UAVs, cancels one attempt and retries it on another UAV. It prints every decision with its reason. Nothing connects to ROS or a real UAV.

`task_assignment.py` keeps the task queue and decides which UAV gets which task. `coordination_kernel.py` stays in charge of each attempt: it holds ownership, checks reports and decides whether completion evidence is good enough. The scheduler does not make frontiers, choose roles by strategy, plan routes or move a UAV.
## What goes in
| Input | From | Record |
| --- | --- | --- |
| Task | Search, perception or an operator | `Task` from `mission_models.py` |
| UAV status and pose | Fleet status and the shared map view | `UAV` |
| Route and travel cost | Route planner | `RouteResult` (valid, blocked or unknown) |
| Restrictions | Existing keep-out and reservation constraints | `OperatingConstraint` |
| Routines | Existing task-to-routine table | `RoutineContract`, e.g. `LAB_ROUTINES` |
| Executor reports | Flight executor (mock here) | kernel `Report` |
| Completion evidence | Its named producer, e.g. views from search | `record_evidence` |
## Rules
- **One task per ID.** `add_task` ignores a repeat and an older `created.revision`. A newer revision updates the task but keeps its status and attempt count. A finished task, or one with an unresolved attempt, is not changed.
- **Eligibility.** A pair is skipped, with a reason, if the UAV is not `operational`, already owns an attempt, lacks a capability, has a status or pose that is too old or on another clock, has a pose outside `map`, has no valid route for the current map revision, or would enter an active keep-out region. Unknown route, health or pose defers the task. A precondition the scheduler cannot check also defers it.
- **Order.** Eligible pairs are sorted by task priority (smaller number first, as in the lab), then the planner's travel cost, then task ID, then UAV ID. Each task and each UAV is picked at most once per round. The `allocation_decision` event names the other eligible UAVs and why the rest were not eligible.
- **Ownership.** Every attempt is reserved through `reserve_execution`, so one UAV and one task have at most one unresolved attempt. Each retry gets a new attempt ID (`task/attempt-2`). `Task.max_attempts` bounds retries.
- **Reports.** `receive_report` passes each report to the kernel. A report with the wrong run, boot, policy version, attempt or order is refused and changes nothing. A repeated report has one effect. Proposed, accepted, applied and finished stay separate states.
- **Completion.** Success needs the task's own evidence from its named producer: every viewpoint for a search, plus a target confirmation for a verification. Reaching a viewpoint is not enough. A refused success is kept as a receipt, the attempt is asked to stop, and a later stop report still works.
- **Cancellation.** `cancel` asks the executor to stop. The task and UAV stay owned until a report confirms the routine is quiescent. Only then can a retry start. A cancelled, failed or rejected attempt makes the task pending (attempts left), failed with an `exhausted` reason (no attempts left) or cancelled (no retry asked for). `summary()` lists unresolved attempts.
## Limits
- All inputs are mocks. The reviewed flight `MissionNode` has no correlated goal/status/cancel contract, so there is no real executor yet.
- The route answer is checked when the attempt starts and when it reports success. Its age limit (`fact_max_age_s`, default 10 s) is shorter than the policy time (20 s), and there is no way yet to refresh it for a running attempt. A long task would have its success refused.
- A map revision change makes running attempts unable to succeed; they must be cancelled and retried.
- Only `has_capability` and `pose_fresh` preconditions are checked. Other precondition kinds defer the task.
- Region reservations are not made; a region that needs one defers the task.
- Motion limits are the same mock values for every proposal.
