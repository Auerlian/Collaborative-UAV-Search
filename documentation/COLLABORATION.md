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
- **Message priority.** Control messages (executor reports and acknowledgements) are handled first. If a success report has a matching second view already queued, that view is checked first, even when the optional budget is zero. Other findings come before coverage summaries. Findings and summaries share `optional_capacity` places. When space runs out, the oldest summary is dropped first. Every optional drop is logged as `message_dropped`.
- **Inbox limits.** The control queue holds up to `control_capacity` messages (32 by default). Identical pending control payloads from the same UAV share one place. A full control queue logs `control_queue_full` and asks the sender to retry after delivery. A coverage summary replaces the queued summary for that UAV and room. Sequence numbers are remembered for the most recent `optional_capacity` UAV and room pairs, so the inbox can reject older summaries for those pairs.
- **Contact gaps.** `lose_contact` marks the UAV's unresolved attempts for reconciliation. The UAV keeps its existing work during the gap and is left out of new assignments. The scheduler refuses evidence for an attempt until it is reconciled.
- **Offline authority (mock executor rule).** Taken from the lab: an applied frontier survey may carry on and buffer results until its policy's `valid_until`, then it stops. Any other attempt stops and buffers nothing. `LAB_OFFLINE_TASKS` holds this list.
- **Reconnect order.** An attempt can resume if it was running when contact was lost, the UAV still reports it, its offline authority is current and the mission is still open. Other attempts are asked to stop. Buffered results for a resumed attempt are checked oldest first. They must be on the run clock, within the attempt's policy time and captured by the time the UAV reconnects. Older evidence cannot replace newer evidence already held.
- **Mission signals.** `send_signal` sends Start, Abort or Complete once per run. The command ID is `<run>/<signal>`. Each acknowledgement must match the run, command and fleet and carry a timestamp between command send and receipt on the run clock. Repeats are ignored. A UAV must acknowledge Start before it can receive work.
- **Abort and Complete.** Both stop new dispatch and use the scheduler's `cancel` (no retry) on every unresolved attempt. They do not disable motors. Out-of-contact attempts are stopped when the UAV reconnects. New sightings are still recorded but get no verification task. Complete is refused until a candidate is confirmed; use Abort to stop early. Only one of the two is used per run.
- **Objective versus closeout.** `objective_met` is logged when a candidate is confirmed. The mission status changes at closeout. The fleet closes when every UAV has acknowledged, all attempts are resolved and all UAVs are in contact before `closeout_timeout_s` (5 s by default). At the deadline, `closeout_timed_out` lists the missing acknowledgements, unresolved attempts and out-of-contact UAVs. Acknowledgements, stop reports and reconnects handled at or after the deadline leave that list intact.

## Limits

- All inputs are mocks. There is no radio, perception model or real executor. The reviewed ROS SLAM drone has no RGB camera, so a real vision run also needs a camera-capable setup and a perception producer.
- Once a UAV and room pair leaves the sequence history, an old summary for that pair can be accepted again. Sightings are deduplicated by observation ID when they are handled, so a repeat delivery still takes a queue place until then.
- The offline rule is the lab's mock executor rule. A real executor would need to agree it.
- Only the first reporter is excluded from verification. A later report of the same candidate from another UAV is stored as a finding but does not exclude that UAV.
- If a confirmed second view's viewpoint evidence is stored but its confirmation is refused, the viewpoint evidence stays recorded. It cannot complete the task on its own.
- Incidents are only listed at closeout. Investigating them belongs to the risk feature.
