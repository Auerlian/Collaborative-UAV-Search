# Risk management and rescue

Run from the repository root:

```sh
python3 risk_example.py
python3 -m unittest test_risk_management -v
```

The example plays two mock runs. In the first, a doorway gets two independent blockers. The search going through it is asked to stop, and a replacement starts on another route only after the stop is confirmed. Clearing the first blocker leaves the doorway closed until the second is cleared with fresh evidence. In the second, uav-1 loses contact. uav-2 looks from a safe point in the hall and sees it down. An operator later confirms the UAV was removed and the areas are clear, and the search is given to uav-2. Nothing connects to ROS, Gazebo, a sensor or a real UAV.

`risk_management.py` holds the risks, the keep-outs they cause and the incidents for missing UAVs. The task scheduler (`task_assignment.py`) still decides who gets each task and still owns each attempt's cancellation. `collaboration.py` still owns the contact gap when a `Collaboration` is passed in.

## What goes in

| Input | From | Record |
| --- | --- | --- |
| A region is unsafe | Mapping or perception (mock here) | `RiskReport` |
| The region is clear again | The same producer (mock here) | `Clearance` |
| A UAV stopped talking | Fleet status (mock here) | `contact_lost(uav, last_region, now)` |
| What an Investigator saw | Its relative-observation producer (mock here) | `StandOffObservation` |
| An operator's recorded word | Operator (mock here) | `OperatorConfirmation` |

## Rules

- **One risk, one keep-out.** Each report makes a `Risk` with its type, region, affected UAV, severity, status, evidence IDs, source and assessment time. The risk ID is `rule:source:uav-or-world:region`, so two sources on one doorway make two risks. Each active risk has its own `KEEP_OUT` constraint. `blocked_routes()` lists every risk closing each region. Clearing one risk removes only its own keep-out.
- **History.** Every opening, update, clearance, refused clearance and review request is kept in `history[risk_id]` with the time, reason, evidence and source. The same events go to the scheduler's log.
- **Rule table.** `RULES` has three entries. `blocked_doorway` is a confirmed obstruction that its own source can clear. `lost_contact` is a suspected occupancy of the UAV's last known region. `downed_uav` is a confirmed occupancy where the UAV was seen. Only an operator can lift the last two, because no agreed sensor can show that a crashed UAV has gone. A stale pose is not in the table: the scheduler already refuses a UAV whose pose is too old and gives that reason.
- **New work.** `active_constraints()` is passed to `TaskScheduler.schedule`. The scheduler's existing keep-out check then refuses any route or goal inside a closed region, with the risk ID in the reason. Unsupported limits, such as a region that needs a reservation, still leave the task deferred with the scheduler's reason.
- **Active work.** When a risk opens, the scheduler asks affected attempts to stop. It also checks active constraints against the regions of each refreshed route. It remembers the latest accepted regions, so a later risk can stop work on that route. The task stays with its current owner until the executor confirms a stop. The register checks affected out-of-contact attempts again on reconnect.
- **Incident states.** `contact_lost`, `confirmed_downed`, `inconclusive`, `contact_restored` and `recovered`. Contact loss opens a suspected incident. Work stays in reconciliation until the attempt is resolved.
- **Investigation.** `request_investigation` makes an `investigate_uav` task for a named stand-off region and viewpoint. The stand-off region cannot be inside a keep-out. The scheduler only offers the task to a UAV with the stand-off observation routine's capabilities (`relative_uav_observation`) and a valid route that avoids every keep-out, including the suspected area. If no UAV qualifies, `note_waiting_investigations` records why on the incident and it stays open.
- **Observations.** A `StandOffObservation` must name the incident, its running investigation attempt and the UAV running it. It must use operational evidence captured after the attempt started. A downed observation closes the region where the UAV was seen and records completion evidence for the investigation. An inconclusive observation leaves the incident open and preserves any earlier downed confirmation.
- **Clearing.** A `Clearance` must name an active risk and its region, come from the source that reported the risk, be newer than the risk's assessment and be at most `clearance_max_age_s` old (10 s by default). Older evidence is refused and the risk is marked for review. `check_reviews` flags risks past their `review_at`. Neither clears anything.
- **Operator confirmation.** The operator must be authorised and the confirmation must be newer than every assessment it lifts. Naming an incident lifts its keep-outs, marks it recovered and resolves attempts still waiting for reconciliation. For risks outside an incident, supply distinct `risk_ids`. All IDs are checked before any keep-out is lifted.
- **Reconnect.** `contact_restored` asks collaboration to reconcile the UAV's attempts. For a lost or inconclusive incident, it records restored contact, withdraws the investigation and leaves the keep-outs in place for operator clearance. The register asks resumed attempts inside a keep-out to stop.
- **Closeout.** The normal fleet closeout event includes unresolved incident IDs when a risk register is attached. The same event still reports acknowledgements and attempt status. The risk report adds the incident details and search progress.

## Small changes to the scheduler

`TaskScheduler` gained `attempt_regions`, `resolve_unreconciled` and `withdraw`. The existing tests in `test_task_assignment.py`, `test_role_assignment.py` and `test_collaboration.py` still pass.

## Limits

- All inputs are mocks. The range/bearing payload in the example is a label. It is not a localisation result, and the region of a downed UAV is supplied directly.
- Nothing here stops a motor, flies a UAV or retrieves one. Stopping a routine is still the executor's job, and recovery is a person's job.
- An operator is trusted by name. There is no authentication.
- Keep-outs apply to every UAV and to whole regions. There are no regional speed or altitude limits from risks.
- A UAV that is recovered by an operator stays out of contact in `Collaboration`, so a fleet closeout there will time out and list it.
- Without a `Collaboration`, `contact_restored` updates the incident but does not reconcile the UAV's attempts. Use `Collaboration` for reconnects.
