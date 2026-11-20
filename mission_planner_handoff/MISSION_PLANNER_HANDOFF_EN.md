# Mission Planner engineering handoff

**Collaborative UAV Search · University of Birmingham MSc Robotics · Intelligent Robotics**

## 1. Project Overview

The team's goal is cooperative indoor search by three UAVs in an initially unknown environment. The deliverable here is a **single-UAV, single-room search loop in the MA52 Gazebo environment**. Given a verified room and an airborne vehicle under operator supervision, the planner chooses the next camera viewpoint, records which parts of the room have been inspected, and finishes or defers the room task with an auditable reason. A separate flight supervisor grants motion authority and returns it to the operator.

| Question | Answer for the demonstrated system |
|---|---|
| Where does the map come from? | **Current mapping source: Gazebo SDF ground-truth geometry.** |
| Where does the vehicle pose come from? | **Current UAV pose source: Gazebo diagnostic ground truth.** |
| Can this branch navigate from a team SLAM map? | **3D SLAM navigation is not yet integrated.** |
| Does full room coverage establish target recall? | **Room coverage completion does not mean all humans were detected.** |
| Can it count or localise real people reliably? | **Reliable real-human 3D localization is not yet validated.** The detector class is the simulated white `game_figure`. |

Use the handoff README for installation. With its prerequisites available, run `bash start_search.sh`, wait for `MANUAL READY`, focus the camera, press **T** and wait for a stable hover. **G** executes one eligible recommendation. **H** starts, pauses or resumes a room session. **X** cancels automatic motion, **L** cancels and lands. Keep focus while executing. The annotated camera view and planning layers use live state. A camera saved with **Space** retains its original pixels. The exact topics, frames and timeout contracts are in the [ROS 2 interface reference](MISSION_PLANNER_INTERFACES_EN.md).

## 2. My Contribution

My responsibility is the inspection decision within the assigned room and its integration with the existing flight and perception systems. These boundaries describe software responsibilities. They do not assign authorship of team environment assets, upstream libraries or pretrained model architecture.

| Already implemented | Where the next engineer should look |
|---|---|
| 2.5D room grid, room membership, door connections, conservative occupancy and geometry checks | [RegionMap and segment intersection](mission_planner/region_map.py) and the reused [SDF reader](target_mapping/map_3d.py) |
| Exposure validation, occlusion, idempotent observation coverage, per-room checkpoint and priority | [Observation](mission_planner/observation_map.py), [RoomCoverage](mission_planner/room_coverage.py), [input verification](mission_planner/inputs.py) |
| Candidate generation, utility, travel cost, range-exclusion proof and decision logging | [Planner and DecisionLog](mission_planner/viewpoint_planner.py) |
| Room-level replanning, task budgets, immutable coverage denominator, interruption and terminal acknowledgement | [RoomSearch](mission_planner/room_search.py), [RoomController](mission_planner/room_executor.py) |
| Single-view and room execution through expiring flight authority, safe stops and manual takeover | [Executor](mission_planner/waypoint_executor.py), [static clearance and tracking](mission_planner/waypoint_geometry.py), [flight supervisor adapter](keybord_control/supervisor.py) |
| Live integration of exposure-stamped detector results, inspection status, RViz overlays and experiment records | [inspection node](mission_planner/planner_node.py), [target mapping adapter](target_mapping/node.py), [RViz layers](mission_planner/rviz_visualizer.py), [one-command entry](start_search.sh) |

**Future integration.** The SLAM team supplies the estimated map and pose. The coordinator assigns rooms and owns team-wide task state. The navigation team supplies online route execution and collision avoidance. The vision team owns detector evaluation and evidence for persistent target identities. The environment team owns scene assets and independent simulation ground truth for evaluation. No team-wide completion protocol or online unknown-space navigator has been demonstrated here.

## 3. Current System Architecture

```mermaid
flowchart TD
    world["MA52 scene and drone_0 in Gazebo"] --> bridge["ROS ↔ Gazebo bridge"]
    sdf["Verified MA52 SDF and collision assets"] --> region["RegionMap and clearance model"]
    sdf --> scene["Simulation 3D map publisher"]
    bridge -->|"RGB, CameraInfo, diagnostic odometry"| mapping["Target mapping · independent YOLO worker"]
    bridge -->|"RGB, diagnostic odometry"| gui["Operator camera · display YOLO worker"]
    bridge -->|"diagnostic odometry"| supervisor["Flight supervisor · sole final command owner"]
    bridge -->|"diagnostic odometry"| exec["Waypoint executor and room controller"]
    gui -->|"input and action events"| supervisor
    supervisor -->|"verified run identity"| mapping
    mapping -->|"exposure, matched pose, K, detector summary"| obs["Observation coverage and inspection priority"]
    region --> obs
    obs --> nbv["Next-best-view decision"]
    nbv -->|"live_viewpoint"| exec
    nbv -->|"room offer"| supervisor
    supervisor -->|"grant, status, stop receipt"| exec
    exec -->|"expiring body-velocity request"| supervisor
    supervisor -->|"private actuator output"| bridge
    bridge -->|"actuation"| world
    scene --> rviz["RViz · gazebo_world_debug"]
    nbv --> rviz
    mapping -->|"bearings and available 3D estimates"| rviz
    exec -->|"room status via planner drawing layer"| rviz
    bridge -->|"diagnostic odometry via UAV visualiser"| rviz
```

The observation map, priority and viewpoint calculation run inside `mission_planner_inspection`. The room controller runs inside `ma52_single_view_executor`. They are separate from the process that owns the motors. The camera GUI and target mapper each instantiate a latest-frame detector. The planner consumes the mapper's accepted exposure packet, including successful inferences with zero boxes. The GUI's overlays are display output. The team SLAM frontend/backend in the environment source tree are outside the one-command launch. [Live node and publisher inventory](mission_planner/outputs/search_integration_20261118T215917Z_Mqfm/room_trial_02/live_graph.json)

The launcher checks the scene identity, simulation clock, RGB/CameraInfo, diagnostic pose, unique command owners, optical transforms, a valid planning exposure and the RViz map subscriber. Its output directory is printed during startup. In each run, backend `next_viewpoint.json`, `planner_trace.csv` and `candidate_scores.jsonl` audit decisions. Room tasks have separate `mission_planner/outputs/auto_room_runs/<run_id>/<room_session_id>/` records including `final_status.json`, `room_search_trace.csv`, waypoint records, trajectory samples and before/after coverage plots. [Launcher](keybord_control/search_launch.py) · [Run manager](keybord_control/run_manager.py)

## 4. Algorithms

1. **Build the room model.** On this map the SDF floor footprints and the source room catalogue identify rooms. Elevated wall segments spanning two room boundaries supply doorway hints. A 0.5 m XY lattice is cut into height bands 0–0.6, 0.6–1.3 and 1.3–2.5 m. A grid cell with positive-volume overlap with a conservative world-axis obstacle bound is occupied. Lights can be hidden in the RViz layer while their collision geometry remains in the planner. Some meshes and cylinders are bounded conservatively, so a nominally occupied cell may include real gaps. The denominator is the count of nonoccupied grid centres in the locked room. It is fixed for that map. [Region construction and room selection](mission_planner/region_map.py#L77) · [Configuration](mission_planner/config.yaml)
2. **Credit an observation.** Validate the inference status, original image timestamp, optical frame, camera matrix, pose match, run and pose epoch. Apply the fixed camera transform to the full vehicle attitude. Project each eligible centre into the image and test the image boundary, near/far clip, 6 m effective range and segment occlusion against the static environmental bounds. An accepted visible centre changes its binary coverage indicator `C` from 0 to 1. Repeat observations leave it at 1. A zero-box image can contribute coverage. The receipt-age limit is 2 s and the pose-match limit is 75 ms. Coverage checkpoints include run, room, hashes, stream, epoch, geometry and calibration identity. [Visibility and validation](mission_planner/observation_map.py#L20) · [Exposure adapter](target_mapping/node.py) · [Checkpoint format](mission_planner/room_coverage.py#L18)
3. **Score the remaining cells.** The default score is `P = (0.8 × (1 − C) + 0.2 × 0.5) / (0.8 + 0.2)`. Unchecked and checked centres therefore have priorities 0.9 and 0.1. This is an engineering heuristic with a uniform prior. Detection confidence and target identities do not enter this formula. [Observation.priority](mission_planner/observation_map.py) · [Weights](mission_planner/config.yaml)
4. **Generate and score views.** Sample every second XY grid index, heights 0.75, 1.15 and 1.65 m, and 45° yaw increments. Precompute predicted visible centres. Require a positive expected gain and an admissible same-room segment. For `N` eligible centres, `G` sums newly visible, unreserved priorities divided by `N`, `V` counts those centres divided by `N`, `O` counts visible previously checked or reserved centres divided by `N`, and `L` is estimated translation divided by room XY diagonal. Select by `U = G + 0.5V − 0.12L − 0.15O`. The `coverage_only` comparison drops the `G` term. The reservation list is empty in the single-UAV run. [Candidate lattice](mission_planner/viewpoint_planner.py#L15) · [Utility and alternatives](mission_planner/viewpoint_planner.py#L96)
5. **Execute and replan.** H locks the room containing the vehicle. The executor filters visited or cooling-down candidates, rechecks the swept segment and sends expiring requests through the supervisor. Static clearance margins are 0.48 m horizontally and 0.14 m vertically. Anonymous physical collision bounds can veto a segment without supplying target identities to the planner. The tracker uses the full vehicle attitude to convert a world translation into body axes. Automatic caps are 0.15 m/s XY, 0.10 m/s Z and 0.25 rad/s yaw. A settled observation requires position within 0.085 m, yaw within 4°, speed below 0.045 m/s and yaw-rate magnitude below 0.055 rad/s for at least 0.60 s, followed by a newer valid exposure. The next segment requires a zero-output acknowledgement. A live exposure can complete coverage during an unfinished segment. [Room execution](mission_planner/room_executor.py#L134) · [Tracking and swept clearance](mission_planner/waypoint_geometry.py)
6. **Terminate explicitly.** Every unchecked centre must belong to one of `REACHABLE_OBSERVABLE`, `OCCLUDED`, `UNREACHABLE`, `UNOBSERVABLE` or `UNKNOWN`. Full observation, or an independently certified continuous-space exclusion for *every* remaining centre, can satisfy the geometric condition if no positive-gain candidate remains. The exclusion implemented here bounds the minimum possible optical range over the allowed room volume. Exhausting a finite lattice alone cannot certify an exclusion. The historic 0.95 configuration field is retained for compatibility. It does not grant completion. In the demonstrated run all 267 were actually observed. [Partition and completion](mission_planner/room_search.py#L30) · [Range proof](mission_planner/viewpoint_planner.py#L52)

Room state and per-leg phase are distinct. A room may be `SEARCHING` while the current leg is `AUTO_NAVIGATING` or `AUTO_ALIGNING`. Valid arrival leads to observing and replanning. Coverage completion preempts the current leg, clears the setpoint and enters `STOPPING`. `SEARCH_COMPLETE` requires a fresh matching release receipt, zero velocity on all four axes, no active automatic grant, motors enabled in flight, manual readiness and a successful terminal audit write. The stop-ack allowance is 2 s. A timeout produces failure and outstanding old authority is still sent stop requests. Pausing or cancelling releases motion authority. An unresolved room, exhausted time/waypoint budget or repeated lack of gain can produce `DEFERRED`. Under the default room policy, the limits are 12 attempts, 300 s wall time including pause, 100 s per leg and two settled legs without sufficient gain. [Stop receipt](mission_planner/room_executor.py#L80) · [Budget and state fields](mission_planner/room_search.py)

## 5. Demonstrated Results

**Archived integration flight, 18 November 2026, UTC.** MA52 contains 17 regions and 52 simulation figures. The single-room result used `sdf_debug`, `gazebo_ground_truth`, one `drone_0`, the horizontal 640 × 480 RGB camera and the approved `model_weights/best_optimized.pt`. Run `run_20261118T221703_703066Z_ea53bc1e`, room session `ded44cc6e3e441cabe1e0978406aa24e`. This table is historical evidence. Consult the [package validation summary](handoff/VALIDATION_SUMMARY.md) for tests actually rerun on this delivery.

| Measure | Independently recorded result |
|---|---|
| Room 0 geometric coverage | 432 room cells, 165 occupied, 267 eligible. From 143/267 (53.56%) to 267/267, 124 newly credited centres. All five remaining categories empty. |
| Waypoints and elapsed time | 101.95 s elapsed. IDs 364, 306 and 334 settled. ID 198 was attempted and retired in transit when the last centres became visible. Four attempts, three settled views. |
| Stop and takeover | Supervisor released at 22:19:23.092093 UTC. Terminal record at 22:19:23.303167 UTC. Motors stayed enabled, `KEYBOARD` ready. In the following 10.10 s each of the two measured velocity topics carried 202 zero commands. No new grant or recommended waypoint. Repeated H rejected, W accepted, L landed. |
| Physical motion after commands reached zero | Peak measured displacement in the first second was 4.16 cm while braking. Over seconds 2–10 it was about 0.022 mm in the simulation. |
| Target records | 101 class-0 box observations during the session. Zero confirmed 3D tracks. `all_targets_confirmed` is null. A unique-human count and target recall are unavailable. |
| Regression basis | 148 automated tests passed with three protobuf deprecation warnings in the archived final suite. These tests and this one room trial establish separate kinds of evidence. |

[Raw postflight measurements](mission_planner/outputs/search_integration_20261118T215917Z_Mqfm/verified_room/postflight.json) · [Camera at completion](mission_planner/outputs/search_integration_20261118T215917Z_Mqfm/verified_room/probe/camera_room_terminal.png) · [RViz at completion](mission_planner/outputs/search_integration_20261118T215917Z_Mqfm/verified_room/probe/rviz_room_terminal.png) · [Archived tests](mission_planner/outputs/search_integration_20261118T215917Z_Mqfm/final_tests.log)

**Earlier attempts and interruptions.** Run `run_20261118T212628_367718Z_7def7f1f` settled four views in 106.60 s. It achieved full coverage at simulation time 113.300 s but continued aligning on the fourth leg before the formal completion. This led to immediate coverage preemption. A later run of manual G commands reached 260/267. Integration trial 01 stopped on the ground because the RViz process and ROS node names differed. Trial 02 triggered the existing watchdog near 265/267 after a roughly 0.38 s status/output gap. Another attempt lost camera focus at 264/267, cancelled and landed. An earlier successful run left a stale recommendation arrow in RViz. The final run cleared the marker and verified the display as well as the motion outputs. The underlying cause of the scheduler/output gap remains open. [Archived timing reconstruction](mission_planner/outputs/search_integration_20261118T215917Z_Mqfm/terminal/historical_timeline.json)

## 6. Current Limitations

- Room boundaries, geometry and static obstacles are known from SDF in advance. The planner does not discover room boundaries from sensors online. Its conservative bounds can reject safe gaps.
- Pose is metric simulator truth. The diagnostic odometry header contains `map` and child `drone_0`, but the display uses `gazebo_world_debug`. The package has no verified transform from a teammate's SLAM map into these coordinates.
- Three-dimensional SLAM, online obstacle avoidance, inter-room autonomous navigation, and multi-UAV coordination have no acceptance result in this system. The operator can reposition between rooms.
- A camera frustum covering a grid centre says nothing about the detector's recall on an occluded body. A box-centre bearing supplies no depth. Optional same-surface manual correspondences produce tentative `visible_surface_proxy` estimates. The automatic path has not validated multi-target 3D localisation or a person census.
- The existing control and inspection JSON packets contain host monotonic times for leases and freshness. The single-host implementation assumes a common monotonic clock. A multi-computer deployment needs a shared source clock with measured uncertainty and receiver-local expiry rules.
- Training results, physical calibration, real flight and generalisation to arbitrary rooms lie outside the room-search experiment. New integration should repeat the flight acceptance with map/pose provenance recorded.

## 7. SLAM Team Integration Requirements

**Inputs to replace.** Supply an estimated metric six-degree-of-freedom pose, map representation and common time base. Preserve per-vehicle local odometry continuity, global correction, tracking state and map revision. The current bridge supplies a planar LaserScan. The teammate KISS-ICP launch expects a point cloud with a different name and frame convention. The frozen teammate source declares a global cloud and an OctoMap input, but no running SLAM map, origin, resolution or map-to-vehicle alignment was validated in the demonstrated launch. See the [inspected input contract](target_mapping/input_contract.json) and [proposal versus implementation table](MISSION_PLANNER_INTERFACES_EN.md).

| Deliverable | Behaviour to agree | Acceptance experiment |
|---|---|---|
| Estimated pose | Position in metres, XYZW orientation, exposure-compatible stamp, reference and child frames, tracking state, covariance when available. Prefer Odometry or stamped covariance plus a status stream. | Fly known translations, rotations and a height change. In a separate evaluator compare signed axes, scale and orientation to references, report temporal coverage and error. Reject samples outside the agreed timestamp window. |
| Shared frames and time | Register `map → drone_N/odom → drone_N/base_link → camera sensor → optical`. Document startup alignment, per-vehicle names, clock offsets and transform authority. | Record TF through startup, a loop closure and a relocalisation. Count exactly one publisher per child edge and resolve each accepted exposure at its stamp. Demonstrate that two separated vehicles do not both report the same unregistered origin. |
| Three-state map | Provide observed free, occupied and unknown space, resolution, origin, frame, timestamp, map/region version and updates. Sparse endpoint clouds require a free-space observation model. | In a known test room, log an unseen region before first observation and check that it stays unknown. Observe it, log the changed cells and updated planner decision. Check obstacle alignment visually and numerically. |
| Map replacement | Replace region membership, occupancy, visibility/occlusion and swept clearance suppliers. Adapt calibration and run, map and pose version checks. Reuse binary evidence, priority, NBV utility, room controller and supervisor contract after changing data adapters. Recompute quantities tied to map revisions. | Launch planning with SDF and diagnostic odometry unavailable to the planning and execution processes. Inspect subscriptions, file accesses and provenance. Demonstrate a room decision and accepted stop using estimated data alone. |
| Lost tracking, drift and correction | Carry a generation or reset event. Pause motion, maintain a safe hold, invalidate affected rays/checkpoints and recompute goals only after alignment is established. Record the correction and recovery decision. | Withhold valid pose, inject a rewind, then provide a revised map. Observe zero motion before stale data can command travel. Show no goal or coverage cell from an incompatible epoch survives without explicit reprojection and revalidation. |

Agree pose, map and safety-error tolerances with navigation before scoring results. The 75 ms pilot gate is a measured integration contract for this system. It supplies a starting criterion, not an accuracy guarantee. The mapping node currently gates inspection packets on `SIM_POSE_DEBUG` and simulator frame names. `RegionMap`, `verify_run` and `validate_view` also enforce MA52 identity. A topic remap alone cannot deliver SLAM integration.

## 8. Multi-UAV Coordination Integration Requirements

The coordinator owns room allocation. Each planner owns the next inspection within its assigned room. The current code hardwires the pilot's control namespace and single-node ownership. Three validated agents will require per-UAV namespaces, separate vehicle supervisors and an agreed shared map/room identity.

| Responsibility | Proposed coordinator contract and acceptance |
|---|---|
| Exclusive assignment | Assign UAV ID, room ID, task ID, owner, monotonically increasing assignment generation, map/region revision and lease. Submit two simultaneous claims for the same room and verify that at most one receives executable authority. |
| Shared progress and completion | Report task status, checked and eligible cells, remaining classes, reasons, outcome and target-evidence semantics. Union version-compatible cell sets. Replaying a progress packet or terminal acknowledgement must leave totals and completion counts unchanged. |
| Heartbeat and failure recovery | Track last heartbeat and lease expiry. Invalidate the previous generation before reassignment, preserve verified coverage and allocate only unfinished work. Simulate loss on a partial room and reject late commands/results from the old generation. |
| Duplicate work and targets | Group shared cells by common grid identity and track which agents inspect them. Keep cross-vehicle detection records separate from confirmed identities. Demonstrate that repeated views and repeated messages add no unique humans without association evidence. |
| Independent evaluation | Hold scene, start conditions, detector, map assumptions and stop policy constant. Compare one UAV, three independent UAVs, three coordinated UAVs, three with one failure and no reassignment, and three with the same failure and reassignment. Report repeated trials, failures, variation and censored timeouts. |

Measure elapsed time to the agreed room/task condition, **union coverage** over a frozen evaluation map, and duplicated coverage using a declared denominator, e.g. repeated vehicle-cell contributions divided by total vehicle-cell contributions. Measure task success over assigned tasks and recovery time from observed loss to a new owner resuming useful work. Score unique targets only with independent ground-truth association and declare the matching/error criterion, otherwise report it as unavailable. Keep simulator truth inside the evaluator. The pilot's 101 detector observations cannot serve as the single-UAV baseline for unique people found.

## 9. Flight Control and Navigation Integration Requirements

A room recommendation expresses inspection intent. The navigation team must convert it to a feasible trajectory using current local observations and handle dynamic obstructions. Keep the supervisor as sole owner of each vehicle's final command channels. The operator and supervisor retain cancel/hold/land authority. A future coordinator can revoke room assignment through the planner without issuing motor commands.

| Boundary | Required behaviour | Acceptance |
|---|---|---|
| Goal and feedback | Use a negotiated action with task/goal ID, frame, source stamp, valid-until, body-origin XYZ, desired yaw, map version, optional room/clearance constraints. Return accepted/rejected, phase, estimated pose and distance, arrival or blockage, cancel acknowledgement and terminal reason. | Execute a same-room goal, replace a goal and send an expired goal. Verify only the newest accepted goal moves, the expired one is rejected and a terminal result is delivered once. |
| Safe path | Validate walls, furniture, ceiling/floor, rotor-swept body, dynamic hazards and trajectory feasibility. Agree who validates door clearance. The current executor only certifies a straight segment against known static geometry. | Test clear and blocked routes and a moving obstruction. Log actual minimum clearance and the decision to stop or replan. Test a real-size doorway independently, in both directions and at constrained heights, before enabling inter-room autonomy. |
| Stop and ownership | Supervisor arbitrates operator, navigator, watchdog, hold and landing. Cancel must revoke the old grant, zero final velocity and expose the result. Loss of pose/map authority must stop autonomous motion. | Capture both final velocity topics, publisher identities and flight state on cancel, stale pose, timeout, GUI failure and landing. Confirm one owner per channel, motors enabled while airborne, and no old motion after manual takeover. |
| Operator recovery | Preserve manual focus controls, H pause/resume, X cancel, L landing, heartbeat and timeout. Resume only after obtaining current room, pose, map and a fresh grant. | Replay manual intervention during navigation and alignment. Verify the permission ends before operator motion and that landing completes after the control UI is closed. |

For the integration meeting, decide frame and vehicle names, SLAM tracking/status transport, map revision semantics, authority/lease time domains, proposed goal/action ownership, shared coverage identifiers and independent evaluation definitions. Record the agreed wire types and mark the corresponding interface rows tested only after an observed integration run.
