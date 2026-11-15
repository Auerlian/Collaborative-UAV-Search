# Multi-agent collaboration

Run from the repository root:

```sh
python3 collaboration_example.py
python3 -m unittest test_collaboration -v
```

The example plays two mock runs. In the first, uav-1 reports a candidate twice and uav-2 verifies it from a second viewpoint, then Complete closes the fleet. In the second, uav-1 loses contact during a frontier survey, reconnects with buffered results, and the run is aborted with one UAV that never acknowledges. Nothing connects to ROS, a radio or a real UAV.

`collaboration.py` handles shared sightings, teammate verification, incoming messages, contact gaps and the mission-wide Start/Abort/Complete signals. The task scheduler (`task_assignment.py`) still decides which UAV gets each task, and the role assigner (`role_assignment.py`) still chooses roles if one is passed in. The kernel still owns each attempt.

## What goes in

| Input | From | Record |
| --- | --- | --- |
| Sighting of a candidate | Perception producer (mock here) | `Sighting` wrapping an `Observation` |
| Second-view result | The verifier's perception producer | `SecondView` with a `Verdict` |
| Coverage news | Search (mock here) | `CoverageSummary` |
| Executor reports and acknowledgements | Each UAV | kernel `Report`, `Ack`, sent as control `Message`s |
| Results kept during a contact gap | The UAV's mock executor | `BufferedResult` |
| Contact lost / restored | Fleet status (mock here) | `lose_contact`, `reconnect` calls |

## Rules

- **Sightings keep their identity.** Each stored `Finding` keeps the source UAV, candidate ID, observation ID, the original capture time, the local receipt time and the evidence reference (`payload_ref`). Evaluation-only observations, other clocks, future times and unknown sources are refused.
- **One mission effect per sighting.** A repeat delivery of the same observation is ignored. A new observation of a known candidate is added to its findings but does not make another task. An observation ID reused with different content is refused.
- **One verification task per candidate.** It is a `verify_target` task for the supplied second viewpoint. The reporter is excluded through `TaskScheduler.exclude_uav`, so the scheduler and the role assigner both skip it with the reason "reporter cannot verify its own sighting". If no other UAV is eligible, the task stays blocked and the candidate stays pending with the scheduler's reason. The rule is never relaxed.
- **Three verdicts.** `confirmed` records the viewpoint and a positive confirmation for the current attempt. The candidate becomes confirmed only after the kernel accepts the attempt's success report. `rejected` records a negative confirmation and stops the attempt without retry. `inconclusive` records nothing and stops the attempt so another try can start, if attempts are left. When none are left the candidate is `unresolved`.
- **Evidence must match.** A second view must name the candidate, its task and the current running attempt. It must come from the UAV running that attempt (not the reporter), from the requested viewpoint, and be captured after the attempt was applied. Anything else is refused. Old evidence cannot complete a new attempt because the kernel ties evidence to the attempt key.
- **Message priority.** Control messages (executor reports, acknowledgements) have their own queue and are all handled every `deliver` round. Findings (sightings and second views) come next, then coverage summaries. A coverage summary for the same UAV and room replaces the queued one, and older sequence numbers are ignored. Findings and summaries share a fixed number of places (`Inbox(optional_capacity)`). When it is full the oldest summary is dropped first. A finding is dropped only when every place holds a finding. Every drop is logged as `message_dropped`.
- **Contact gaps.** `lose_contact` marks the UAV's unresolved attempts for reconciliation with the kernel's `lose_contact`. This is a communications state, not a crash. The task and UAV stay owned, so nothing is reassigned during the gap, and evidence for the attempt is refused until it is reconciled.
- **Offline authority (mock executor rule).** Taken from the lab: an applied frontier survey may carry on and buffer results until its policy's `valid_until`, then it stops. Any other attempt stops and buffers nothing. `LAB_OFFLINE_TASKS` holds this list.
- **Reconnect order.** `reconnect` reconciles each attempt first. If the UAV no longer runs it, the policy expired during the gap, it was not running when contact was lost, or Abort/Complete was sent meanwhile, the attempt is asked to stop and its buffered results are not used. Only then are buffered results used, oldest first, with their original capture time. A result for another attempt, outside the policy time, for a task without offline authority, or older than evidence already held is refused.
- **Mission signals.** `send_signal` sends Start, Abort or Complete once per run. The command ID is `<run>/<signal>`. Each UAV acknowledges with an `Ack`; acks for another run or an unknown command are refused, and repeats are ignored. Nothing is dispatched before Start, and only UAVs that acknowledged Start are offered work.
- **Abort and Complete.** Both stop new dispatch and use the scheduler's `cancel` (no retry) on every unresolved attempt. They do not disable motors. Out-of-contact attempts are stopped when the UAV reconnects. New sightings are still recorded but get no verification task. Complete is refused until a candidate is confirmed; use Abort to stop early. Only one of the two is used per run.
- **Objective versus closeout.** `objective_met` is logged when a candidate is confirmed. The mission status changes only at closeout. `check_closeout` closes the fleet when every UAV acknowledged, no attempt is unresolved and no UAV is out of contact. After `closeout_timeout_s` (5 s by default) it ends anyway with `closeout_timed_out`, listing the missing acknowledgements, unresolved attempts and out-of-contact UAVs.

## Limits

- All inputs are mocks. There is no radio, perception model or real executor. The reviewed ROS SLAM drone has no RGB camera, so a real vision run also needs a camera-capable setup and a perception producer.
- Message sequence numbers are only used to drop older coverage summaries. Sightings are deduplicated by observation ID when they are handled, so a repeat delivery still takes a queue place until then.
- The offline rule is the lab's mock executor rule. A real executor would need to agree it.
- Only the first reporter is excluded from verification. A later report of the same candidate from another UAV is stored as a finding but does not exclude that UAV.
- If a confirmed second view's viewpoint evidence is stored but its confirmation is refused, the viewpoint evidence stays recorded. It cannot complete the task on its own.
- Incidents are only listed at closeout. Investigating them belongs to the risk feature.
