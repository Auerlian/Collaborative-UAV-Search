# Shared mission records

Run the example from the repository root.

```sh
python3 mission_example.py
python3 mission_example.py --output /tmp/mission-records.json
```

The example saves and reloads one mock UAV, a room inspection task, its proposed assignment and two observations. The code uses Python’s standard library.

## How the records fit together

- A **UAV** has an ID, capabilities and an estimated pose. A pose records its coordinate frame, source and measurement time.
- A **Task** describes the work and what evidence completes it. An **Assignment** names one attempt by one UAV. In the example, the task is pending while its first assignment is proposed. A retry keeps the task ID and gets a new assignment ID.
- An **Observation** points to sensor data. The mock camera detection has no world pose yet. The dataset label has a position marked `evaluation_only`.

| Mission concept | Main record |
| --- | --- |
| Mission control | `Mission` and `WorldState` |
| UAV | `UAV` and `PoseEstimate` |
| Role | `RoleProfile` |
| Behaviour | `BehaviourProfile` |
| Task | `Task` and `Assignment` |
| Risk | `Risk` and `OperatingConstraint` |
| Room | `Room` and `CoverageEstimate` |
| Object or target | `TrackedObject` and `Observation` |
| Shared map | `MapSnapshot` |

## Checks to know about

Positions use metres, time uses seconds and angles use radians. Quaternion fields use `x, y, z, w` order. `None` means the value is unavailable. Records reject invalid IDs, numbers and ranges where those fields are validated.

`Provenance.observed_at` is the measurement time. Heartbeats and stored kernel facts also record local receipt time. The kernel’s `age()` returns `None` for different clock IDs or backwards time.

Operational poses, task waypoints and map origins reject data labelled `evaluation_only`. The model relies on producers to label the source correctly.

`coordination_kernel.py` tracks the phase of one attempt. Its `ASSIGNMENT_STATUS_FOR_PHASE` table links that phase to the shared assignment record. For example, `applied` maps to `running`, and `reconcile` means the attempt needs checking before its UAV or task can be reused.

## JSON and a quick regression check

`model_io.py` writes version 1 bundles containing UAVs, tasks, assignments and observations. The explicit readers rebuild those records and run their input checks. Enum values and missing fields such as a `None` pose survive a round trip. The file also has read-only helpers for the lab’s saved traces and races.

```sh
python3 -m unittest test_mission_models test_model_io
```
