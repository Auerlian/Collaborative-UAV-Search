# Shared mission records

`mission_models.py` holds the domain records for mission control. `coordination_kernel.py`
holds the execution protocol records (keys, facts, reports). These are plain Python
dataclasses with no ROS imports. Each record is defined once, in one of these two files.
`kernel_example.py` and `mission_example.py` are mock fixtures, not real UAV data.

Units: metres, seconds and radians. Orientation is a quaternion in `x, y, z, w` order.
`None` means "not known" or "not measured". It never means zero or certain.

## The nine concepts

| Concept | Main record | Supporting records |
| --- | --- | --- |
| Mission control | `WorldState` (shared read view), `Mission` | `Stamp`, `Provenance` |
| UAV | `UAV` | `PoseEstimate`, `Point3`, `Capability`, `HealthStatus`, `ExecutionState` |
| Role | `RoleProfile` | `RoleKind` |
| Behaviour | `BehaviourProfile` | `AltitudeBand`, `ExecutionPolicy` |
| Task | `Task` | `Goal`, `Condition`, `Guard`, `TaskResult`, `Assignment` |
| Risk | `Risk` | `OperatingConstraint`, `RegionReservation` |
| Room | `Room` | `Region`, `CoverageEstimate` |
| Object / target | `TrackedObject` | `Observation`, `LabelHypothesis` |
| Shared map | `MapSnapshot` | `WorldState` |

Kernel protocol records support the Task and Assignment concepts. `ExecutionKey` names one
attempt, `Fact`/`Update` carry evidence, `Report` is an executor message and `Execution`
tracks the `Phase` of one attempt. The lab's simulator fixtures (`SearchTask`, `Sighting`,
`Scenario` in `phase1_sim.py`) were not brought across.

## IDs

| ID | Meaning |
| --- | --- |
| `UAV.id` | One physical (or simulated) UAV, e.g. `uav-1`. Stays the same for the whole run. |
| `Task.id` | One piece of work, e.g. `task-1`. Kept across retries. |
| `Assignment.id` | One attempt to do a task on a UAV. A retry gets a new assignment ID. |
| `Assignment.attempt` | Attempt number for that task, starting at 1. |
| `Assignment.version` | Revision of the same attempt's assignment record, starting at 1. |
| `Observation.id` | One sensor result envelope; the payload lives at `payload_ref`. |
| `Stamp.clock_id` | Clock and run identity, e.g. `simulation:mock-run-1` or `receiver:boot-1`. |
| `Provenance.producer` | The component that made the value, e.g. `mock-localiser`. |

## States

`TaskStatus` describes the task as a whole. `AssignmentStatus` describes one attempt.
A task can stay `pending` while its first attempt is `proposed`, and a task can go back to
`pending` after an attempt `failed` if it still has attempts left.

| TaskStatus | Meaning |
| --- | --- |
| `pending` | Waiting for an attempt to be accepted. |
| `assigned` | An attempt has been accepted but has not started running. |
| `running` | An attempt is running on a UAV. |
| `completed` | The completion criteria were proven. |
| `blocked` | It cannot start now (for example a precondition is unknown or false). |
| `failed` | No attempts are left, or a failure condition was met. |
| `cancelled` | Mission control stopped the task. |

The kernel tracks one attempt with `Phase`. `ASSIGNMENT_STATUS_FOR_PHASE` in
`coordination_kernel.py` maps each phase to the `AssignmentStatus` with the same meaning:

| Kernel `Phase` | `AssignmentStatus` | What it usually means for the task |
| --- | --- | --- |
| `proposed` | `proposed` | Task stays `pending`. |
| `accepted` | `accepted` | Task is `assigned`. |
| `applied` | `running` | Task is `running`. |
| `cancel_requested` | `cancel_requested` | Task keeps its state until the UAV confirms. |
| `cancelled` | `cancelled` | Task goes back to `pending` or becomes `cancelled`. |
| `succeeded` | `succeeded` | Task is `completed`. |
| `failed` | `failed` | Task goes back to `pending` (retry left) or becomes `failed`. |
| `rejected` | `rejected` | Task stays `pending` for another UAV. |
| `reconcile` | `reconciliation_required` | Contact was lost; the UAV and task stay owned until checked. |

The right-hand column is a description only. This branch has no code that changes task
status from attempt phases; that belongs to task assignment.

`MissionStatus` is the state of the whole mission: `running`, `completed` (target verified),
`aborted`, `timed_out` (time budget used up) or `exhausted` (nothing left to try).
`Mission.status` must be a `MissionStatus` member; a plain string is rejected.

## Input checks

Records check their own fields when they are created and raise `ValueError` naming the field.

- IDs, producers, frames and payload references must be nonempty strings.
- `Point3`, quaternion and covariance values must be finite numbers (no NaN or infinity).
- A quaternion has exactly 4 values and is not all zeros. A covariance is `None` or 36 values.
- Label scores are within [0, 1]. Battery and progress fractions are `None` or within [0, 1].
- `Provenance.revision`, `Assignment.attempt`, `Assignment.version` and
  `Task.max_attempts` are integers of at least 1. `Task.priority` is an integer.
- Policy versions on `UAV` and `Assignment` are `None` or integers of at least 1.
  `Task.progress_timeout_s` is `None` or a positive finite number.
  `Assignment.failure_reason` is `None` or a string. `Condition.threshold` is `None` or finite.
- A missing covariance, world pose, score or battery stays `None`. It is not filled with 0.

## Time and clocks

`Stamp(seconds, clock_id)` is a time on one named clock. `age(now, earlier)` in
`coordination_kernel.py` returns `None` when the two stamps use different `clock_id`
values or when time went backwards. `None` means "cannot compare", so a stamp from another
run or clock is never treated as fresh. `Provenance.observed_at` is when the producer
measured the value. `UAV.last_heartbeat_received` and kernel `StoredFact.received_at` are
receipt times on the coordinator's own clock.

## Live evidence and evaluation-only data

`Provenance.origin` is `operational` for evidence mission control may act on, and
`evaluation_only` for offline labels such as `dataset/train/metadata.jsonl` or the
`/evaluation/.../ground_truth` topic. An operational `UAV`, `Observation`, `TrackedObject`
or `Task` (its `goal.waypoint`) cannot hold a pose whose provenance is `evaluation_only`,
so copying a labelled pose into it raises `ValueError`. `WorldState` rejects an
evaluation-only observation, object, risk or map, and also checks the nested UAV poses,
observation and object world poses, and task goal waypoints.

Origin is trusted as written. Code that deliberately sets `origin` to `operational` on a
labelled pose, or a saved file edited by hand, passes these checks.

## Saving and loading (JSON)

`model_io.py` converts `UAV`, `Task`, `Assignment` and `Observation` records (and the small
records inside them) to and from plain dictionaries, one pair of functions per record.
`save_records(path, records)` and `read_records(path)` write and read a bundle with
`"format": "uav-mission-records"` and `"version": 1`.

- Enums are saved as their string value and read back as enum members.
- `None` is saved as `null` and read back as `None`.
- Tuples and frozensets are saved as lists (frozensets sorted).
- A missing or extra field, an unknown enum value, a different format or a version other
  than the integer 1 (`true` and `1.0` are refused) raises `RecordError` (a `ValueError`)
  naming the record and field.
- NaN and infinity are refused when writing and when reading.

`read_legacy_trace(path)` reads the lab's old `.jsonl` mission traces and
`read_race_summary(path)` reads `uav-clearance-race-v1` files. Both return plain
dictionaries and never rewrite the file.

First 24 lines of `python3 mission_example.py --output /tmp/mission-records.json`, copied
unchanged. Keys are sorted, so `format` comes after `assignments`. The full file is 201
lines; `observations`, `tasks`, `uavs` and `version` follow.

```json
{
  "assignments": [
    {
      "accepted_at": null,
      "applied_policy_version": null,
      "attempt": 1,
      "behaviour_profile_id": "inspect-slow",
      "failure_reason": null,
      "id": "assignment-1",
      "issued_at": {
        "clock_id": "simulation:mock-run-1",
        "seconds": 12.5
      },
      "last_progress_received": null,
      "requested_policy_version": null,
      "role_profile_id": "finder-default",
      "status": "proposed",
      "task_id": "task-1",
      "uav_id": "uav-1",
      "version": 1
    }
  ],
  "format": "uav-mission-records",
  "observations": [
```

## Run the example

```bash
python3 mission_example.py
python3 mission_example.py --output /tmp/mission-records.json
python3 -m unittest test_coordination_kernel test_mission_models test_model_io
```

The example builds uav-1 with an estimated pose in `map`, one pending task, its proposed
first attempt, a live camera observation whose world pose is unknown, and one
evaluation-only dataset label. It saves them, reads them back and checks they are equal.
Expected output:

```text
Shared record example (mock data, no ROS or flight).
Saved and read back a temporary file (use --output PATH to keep it)
UAV uav-1: health=operational, pose frame=map, battery=None
Task task-1: status=pending
Assignment assignment-1 (attempt 1 of task-1 on uav-1): status=proposed
Observation obs-1: origin=operational, world pose unknown
Observation eval-obs-1: origin=evaluation_only, labelled pose in world
```

To also read the lab's saved trace and race files, set `MISSION_LAB_DIR` to the lab's
`mission_control_draft` folder before running the tests. Without it those two tests are
skipped.

## Limits

- All example values are mock fixtures. There is no ROS adapter; nothing here reads topics.
- Only `UAV`, `Task`, `Assignment` and `Observation` (with their small records) can be saved.
- `Observation` has no separate receipt-time field yet.
- The lab's own `models.py` is still a separate copy used by the lab simulator.
