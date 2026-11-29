# Integration boundaries

| Area | Current implementation | Use by the team |
| --- | --- | --- |
| Core planning | `region_map.py`, `observation_map.py`, `viewpoint_planner.py`, `room_coverage.py`, `room_search.py` | Run the offline demonstration or reuse the functions with pinned MA52 geometry and a validated observation adapter. |
| ROS 2 integration | `planner_node.py`, `waypoint_executor.py`, `inputs.py`, `target_mapping/node.py` | Consume live frame/goal/status records; internal wire fields and timing are documented in the interface table. |
| Simulation adapter | `keybord_control/ma52_scene.py`, `simulation.py`, `supervisor.py`, `camera_compat.py` | Staged one-command launch, Gazebo diagnostic pose, sole final speed owner and reviewed motion/stop/landing contract. |
| Visualization | `rviz_visualizer.py`, `target_mapping/map_3d.py` and the standard RViz config | The default shows the middle height band while coverage counts inspectable cells over all bands. Display options do not alter collisions. |

## SLAM → Mission Planner

**IMPLEMENTED** The live camera path supplies original time-stamped images, CameraInfo and optical frame metadata. The tested planner uses `gazebo_world_debug`, SDF geometry and diagnostic odometry. See the current data fields, ownership and timing in the interface table.

**PROPOSED** Supply the map frame, metric pose with orientation, timestamped TF, map revision, pose validity and covariance or uncertainty, observed free, occupied and unknown volumes, and collision geometry. Define loss and relocalization behavior. Replace the SDF oracle before testing unknown-space search. Test invalid-pose hold/cancel and pose alignment with an independent reference.

## Coordinator ↔ Mission Planner

**IMPLEMENTED** One `drone_0` room session, room authority/lease on the local supervisor, room progress and terminal coverage, room IDs, an immutable failure reason and remaining cell classifications in task archives. H pause/resume uses the active live session. Previous evidence and archives are available for replay and audit; automatic restoration of in-flight motion after a restart is outside the existing contract.

**PROPOSED** Namespaced drone ID, assigned room/frame, task ID, ownership lease, explicit cancel/reassignment and versioned map. Return current room, coverage denominator/numerator, progress, completion acknowledgement, failure, unfinished cells and stamped target observations. Use task IDs for deduplication and require valid authority before commands.

## Mission Planner ↔ Flight Control

**IMPLEMENTED** A candidate carries a goal ID, target XYZ and yaw in the simulation frame. The existing executor gates admissibility, drives a same-room segment and reports navigation/settling/observation phases. Expiring requests go through the supervisor. The manual-control status provides agreement on motion ownership, release, terminal zero and landing state. See the [interface table](../MISSION_PLANNER_INTERFACES_EN.md) for actual ROS topics and per-message fields.

**PROPOSED** Replace the simulation-specific executor with an action or equivalent goal/status contract carrying frame/time, goal ID, target XYZ/yaw and constraints. The navigation provider returns acceptance, executing/arrived state, structured failure and cancel acknowledgement. Independently verify no duplicate final speed publisher, local obstacle handling, bounded motion, manual override and landing under stale input.
