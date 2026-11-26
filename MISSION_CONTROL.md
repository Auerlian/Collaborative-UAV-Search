# Mission Control
Mission Control is a local viewer for live strategy experiments and recorded
missions. Run it from the repository root:
```bash
python3 mission_server.py --open
```
On macOS you can double-click `Launch Mission Control.command` instead. The
server binds only `127.0.0.1:8765` (`--port 8766` picks another port). Saved
experiments and recordings go in `mission_runs/`, which Git ignores. Ctrl+C
stops the server and the running experiment.

Opening `mission_dashboard.html` directly as a file gives replay-only mode: you
can import files, but experiments and saved runs need the server.

Nothing here talks to ROS, Gazebo or a real UAV. Mission and optimisation
decisions stay in the team's Python modules. The page replays their recorded
events and shows their reasons.

## The launch screen and the final mission
Home (`#/home`) is the launch screen, with no sidebar. Its hero card, **Search the Building**, launches the final
mission (the Combined Mission) with three choices:
- **Mission:** find the targets (stop when all are found), or full search.
- **Difficulty:** the generator's target difficulty, easy, medium or hard.
- **Hidden targets:** 1-6. The world gets exactly that many: `min_targets`, with `extra_target_chance` 0.

It always uses a random world, 3 drones, the YOLO detector and James's best evolved 3-drone fleet plan. It then
opens Mission Control. While a mission runs, the button becomes **Watch Live**, next to **Stop mission**.
**Advanced settings** opens the Final Mission page (`#/demo/combined`): seed, fleet plan, detector, the
known-floor-plan mode and the pre-flight checks.

Under the hero are the six developers' cards: Alex · World & Dataset, Ma · Vision, Fan · Room Search,
Ahmad · SLAM, Abdal · PX4 Navigation and James · Fleet Coordination. Each card's **View Demo** opens that demo's
page. The demo pages have no sidebar either; the simulation analysis pages keep theirs.

**Final Mission → Launch mission** runs the Combined Mission with James's best evolved fleet plan (selectable),
then two extra steps:

| Step | Command | What it does |
| --- | --- | --- |
| `live_feed` | `python3 mission_live_feed.py --world world.sdf --drones N --out mission_runs/missions/<run>/live --mission .../mission.json` | Reads Gazebo truth, the navigation poses, the drone cameras, the OctoMap (`/occupied_cells_vis_array`), the detector's boxes and room_mission_node's `mission.json`; writes the live state every 0.25 s and records it |
| `target_detector` | `mission_planner_handoff/.venv-yolo/bin/python mission_target_detector.py --drones N` | Ma's `chameleon_best.pt` on the newest frame of each drone in turn (3 frames/s in all), boxes on `/mission_live/detections` |

The detector can be switched off on the launch form (it slows the simulation on a CPU). The live feed places
each box on the floor from the drone's own navigation pose and the camera mount, merges sightings within 1 m,
and confirms a target seen twice. The true target positions are only used to say whether a confirmed target
matches one.

**Mission Control** (`#/live`) fits one screen with no scrolling at 1366×768 and up.
- **Header:** with the server status.
- **Mission strip:** LIVE, PAUSED, REPLAY or COMPLETE; the run; then mission time, area explored (rooms searched
  in the known-floor-plan mode), targets found and risks detected. Its controls are Pause, Stop, Replay Mission
  (the recordings) and Mission Settings.
- **Left column:** a card per drone (what it is doing: exploring, searching, verifying, waiting, returning, lost or
  landed; its speed; its room; its role and task), the targets found and remaining, and the mission log.
- **Risk zones (exploration mission):** built from the drones' own map as it grows. No hazard is invented.
  - High: doorways and gaps up to 1.3 m wide, and 1.5 m around a crash site.
  - Medium: spaces up to 2.2 m wide, cluttered floor and the edge of the mapped area.
  - Low: furniture below flight height and objects hanging above it.
  Mission control caps each leg's speed at the highest zone it crosses: 0.25, 0.35 or 0.45 m/s. A drone whose risk
  profile tolerates less than the zone's level goes 15% slower still, and drones with a cautious profile keep away
  from crash sites. Next to furniture, with nothing hanging nearby, legs are flown at 1.3 m instead of 1.15 m. The
  map is shared, so every drone uses the zones the others found. The known-floor-plan mission keeps James's hazard
  rooms.
- **Middle, four views:** the Gazebo map (spectator view: walls, furniture, true targets, drones with their trails
  and camera cones), the LiDAR OctoMap (drag to turn), the search grid and the risk zones (James's hazard levels,
  revealed as drones enter, and incidents). The search grid shows what the drones have mapped, the floor their
  cameras have searched and the frontiers; in the known-floor-plan mode it shows Fan's per-room coverage.
- **Right column:** the three drone cameras with their YOLO boxes.

Missions are named "Mission N · Wed 25 Nov, 10:06" (N counts the missions flown); the folder keeps its unique id. The Mission Log's ⤢ opens the whole log (`GET /api/live/log`, from the run's mission.json), with filters for each drone, targets and problems; a replay shows the log up to its current time. Clicking a drone card or camera highlights that drone everywhere. ⤢ enlarges one view, and target, room and
crash events pop up.

**Replay** (`#/live/<mission run>`, or the bar's recording list) plays the recording at 1×, 2×, 4×, 8× or 16×
with a scrubber. A recording is `mission_runs/missions/<run>/live/`:

```text
world.json          rooms (bounds, labels, doors), wall and furniture boxes, Fan's grid at the search height,
                    camera intrinsics and mount, the true targets
frames.jsonl        one state every 0.5 s of simulation time (the same object as state.json):
                    sim_t, mission_t, drones{truth, nav, speed, room, role, task, job, leg, state},
                    tasks[], hazards, revealed, incidents, decisions, notes, targets, detections, cameras
octomap/<ms>.json   OctoMap snapshots every 5 s: {step, cells: [i, j, k, ...] in steps}
cams/<drone>/<ms>.jpg  camera frames, 1 per second per drone, 480 px wide
```
About 1.5 MB a minute for three drones. Routes: `GET /api/live` (the running launch), `/api/live/world`,
`/api/live/octomap`, `/api/live/cam/<drone>`, `/api/live/log` (every note and decision), and with `?run=<mission run>` (plus `&ms=` for snapshots and
frames) `/api/live/frames` and `/api/live/index`; `GET /api/live/runs` lists recordings.

## Fleet Coordination demo

James's home-screen card opens a Fleet Coordination preview with an **Open replay** button. The replay looks for a
recorded three-drone exploration mission with a shared risk snapshot and a logged
narrow-passage wait. The replay opens paused at the first matching wait. The
chapter buttons jump to recorded waits, and the drone cards show recorded jobs,
risk zones and commanded speed limits. The risk map uses navigation poses.

If there is no matching recording, the page links to final mission setup.
Record an exploration run with three drones and a logged passage wait to
populate the demo. Saved Python experiments are kept for use by the Final Mission’s fleet-plan settings.

## World & Dataset viewer

Alex's page opens a 3D cutaway of the saved Gazebo world. **Generate world**
selects the new SDF and opens it in 3D. Drag to orbit, or focus the view and
use the arrow keys and +/−. Furniture and target meshes are shown as bounding
shapes. Choose **Top-down layout** to see the floor plan, or use the file picker
to inspect another saved world. **Open in Gazebo** starts the
native viewer with the selected file. **Preview layout** draws the generator’s
proposed rooms and furniture before writing a world. World settings, dataset
capture and launcher logs are alongside the map.

## Demo pages
Each developer card (and Advanced settings) opens a page with the demo's prerequisites, its
options, Start and Stop buttons, its state (ready, needs setup, starting, running, stopping, finished, stopped or
failed), the commands it ran, their logs and any result the demo writes. "← Home" returns to the launch screen.

Mission Control only starts the team's own launchers. Each launch gets its own process group and log folder in
`mission_runs/launches/<launch id>/`. Stop sends Ctrl+C (SIGINT), as a terminal would. If the launcher has not
exited after its own timeout (90 s for the MA52 launchers, so the drone can land), Stop sends SIGTERM, then SIGKILL.
The same demo cannot start twice (each World & Dataset action is its own slot). Demos may run together unless they
share a resource, and a refused start names the demo and the shared resource. The resources are:

- **ROS 2 domain.** Combined Mission uses the server's `ROS_DOMAIN_ID` (default 0). MA52 Vision and Room Search force
  domain 73 from `current_others/project_config.json`. Mission Control gives SLAM, PX4, a real dataset capture, the
  control panel and the Gazebo world viewer their own domains (31–35 by default, skipping the other two). Topics such as
  `/clock`, `/drone_0/*` and `/drone1/points`, TF frames and node names therefore never mix. The run panel shows the domain:
  `export ROS_DOMAIN_ID=<n>` to inspect it from a terminal.
- **Gazebo partition.** `start.py`, `px4_demo/start.py` and `capture_dataset.py` choose their own. MA52 uses
  `collaborative_uav_assignment`. Mission Control sets `mission_control_slam` and `mission_control_world_view`.
- **Ports and locks.** PX4 holds UDP 8888 and SITL instance 0. Combined Mission holds UDP 8888 and SITL instances 0 through 2 when configured for three drones. MA52 holds its simulator lock.
- **Files.** Combined Mission holds `world.sdf` while it runs, because its saved setup describes that file. Generating
  into `world.sdf` and the control panel are refused until it stops; a world written to `mission_runs/worlds/` is not.
  A real capture and the control panel share `used_seeds.txt`.

| With Combined Mission running | Result |
| --- | --- |
| Vision, Room Search, standalone SLAM | Runs alongside (separate domain and partition) |
| PX4 Navigation | Refused while Combined Mission holds PX4's XRCE port and SITL instance |
| World generate to `mission_runs/worlds/`, Open in Gazebo, dataset (plan-only or real) | Runs alongside |
| World generate to `world.sdf`, native control panel | Refused: `world.sdf` |
| Strategy Race | Independent (Python job runner, no ROS) |

Other refused pairs: Vision with Room Search (MA52 domain 73, partition and lock), and a real capture with the control
panel (`used_seeds.txt`). If the server's own `ROS_DOMAIN_ID` is 73, Combined Mission and MA52 are refused together.
A stopping launch keeps its resources until its processes have exited. Running several Gazebo worlds at once needs
enough CPU, GPU and memory. Mission Control does not check that.

A missing tool, asset or configuration is listed with its fix before anything starts. ROS commands run through `bash` with
`/opt/ros/jazzy/setup.bash` and `ros2_ws/install/setup.bash` sourced.

| Button | Entry point | Prerequisites | What you should see | Gap |
| --- | --- | --- | --- | --- |
| **Alex · World & Dataset** | `generate_world.py`, `capture_dataset.py`, `control_panel.py` | Python only for preview, generate and plan-only capture. Gazebo for a real capture and "Open in Gazebo". Tkinter for the panel. | A top-down preview drawn from `generate_world.generate`. After Generate, the resolved seed (random or explicit) and the `.sdf` path (`mission_runs/worlds/world-seed<N>.sdf`, or `world.sdf` for `start.py`). For a capture, the dataset folder and its image count. | The capture chooses its own unused seeds and writes them to `used_seeds.txt`. Tk ignores Ctrl+C, so Stop terminates it after 5 s. |
| **Ma · Vision** | `mission_planner_handoff/run_ma52.sh` when MA52 is provisioned; otherwise `main.py run --scene generated --detect --weights model_weights/chameleon_best.pt` (option `scene`: `auto`, `ma52`, `generated`) | Ubuntu, ROS 2 Jazzy, Gazebo, a desktop, `.venv-yolo`; for MA52 the provisioned `Ma_EnvGen_52People_20261115` scene, validated UAV and `model_weights/best_optimized.pt`; for the generated world `runtime_project/world.sdf` and `model_weights/chameleon_best.pt` | Gazebo with MA52 or the generated world and the camera window with boxes, labels and confidence. The page shows the scene and the model scope (`0: game_figure` for MA52, `0: target` for the chameleon model). On a slow CPU, boxes can be up to 2 s behind and are labelled so. | The MA52 detector is for the simulated figure only. Real-human localisation is not validated. |
| **Fan · Room Search** | `mission_planner_handoff/start_search.sh` | As Vision, plus `rviz2` | The camera window and RViz coverage. Keys: T take off, H start/pause/resume, X cancel, G next viewpoint, L land. The result (planner state, coverage, launcher stages) is read from the newest `mission_planner/outputs/search_*/`. | The pose is Gazebo ground truth and the map is Gazebo SDF geometry (`gazebo_ground_truth`, `sdf_debug`), both diagnostic. Not SLAM. |
| **Ahmad · SLAM** | `ros2 launch drone_slam_sim sim.launch.py publish_gt_tf:=false rviz:=false`, `ros2 launch slam_backend slam_stack.launch.py`, `rviz2 -d mission_control_slam.rviz` | Ubuntu, ROS 2 Jazzy, Gazebo, `kiss_icp`, `octomap_server`, and `drone_measurements drone_frontend slam_backend drone_slam_sim` built | The scripted route through the three rooms. RViz fixed on `map` with `/map/cloud`, the OctoMap occupied cells and `/map/drone1/path`. SLAM owns `map → drone1/odom → drone1/base_link`. | No pass/fail result is written. Watch RViz and the logs. |
| **Abdal · PX4 Navigation** | `python3 px4_demo/start.py --px4-dir <dir>`, the SLAM stack, RViz, `ros2 run drone_flight drone_flight` | Ubuntu, ROS 2 Jazzy, Gazebo, MicroXRCEAgent installed (managed by `start.py`), a PX4-Autopilot checkout matching `px4_msgs`, and the workspace packages built (including `px4_msgs custom_action_interfaces drone_flight`) | Gazebo with one PX4 drone and RViz with the SLAM map. "Send waypoint" runs `ros2 action send_goal /target_setpoint_coordinates … --feedback` and shows the feedback and the reached or blocked result. | One drone in the test room. `python3 start.py` stays the separate root simulator. On a machine without a GPU render node (e.g. the lab VM) the card defaults to the light lidar (`start.py --lidar light`, 256×16 at 5 Hz) so SLAM keeps up; the "Slow machine" checkbox overrides it. |
| **James · Strategy Race** | `strategy_jobs.StrategyJobs` (feature 7) | Python only | The experiment form with the optimiser seed and the development and validation scenario seeds kept separate. Then the race lanes (role and task timeline), results, promotion and saved replays. | Mock missions. |
| **Combined Mission** | Mission Control (`#/all`) generates `world.sdf`, starts `px4_demo/start.py --drones 1|3 --world world.sdf`, then `px4_demo/launch_generated_slam.py` and one `drone_flight` navigator per drone. **Mission** also starts RViz (`mission_room_search.rviz`) and `room_mission_node.py --rooms all|<list>` | Ubuntu, ROS 2 Jazzy, Gazebo, PX4-Autopilot, MicroXRCEAgent and built workspace packages (rebuild `custom_action_interfaces drone_flight slam_backend` after pulling). `px4_dir` can select the PX4 checkout. | Setup: PX4 sensor fleet and multi-drone KISS/GTSAM/OctoMap graph on the Combined ROS domain. Mission: the team's FleetCoordinator assigns SEARCH_ROOM tasks (FINDER role); each drone flies door routes and viewpoints and reports VIEWS_DONE coverage; RViz shows per-room coverage (blue to green) and each drone's path; the record is `mission_runs/missions/<run>/mission.json`. | Target detection/verification is not in the loop yet (the mission closes with Abort, as Collaboration only allows Complete after a verified target); no landing at the end; only doorway locks for deconfliction. Without a GPU: light lidar and headless Gazebo by default. |

## Moving around
**All simulations** shows every simulation in the loaded data. Open one to get
its areas: Overview, 3D Map, Fleet, Cameras, Tasks, Risks, Targets and Events,
plus Optimisation and Sources. The sidebar keeps a link back to All simulations
and a simulation switcher. On a narrow screen the sidebar becomes a drawer.

Select a UAV from the fleet list or its map marker to see its Status, Camera
and History. The selection belongs to one simulation, so `uav-1` in one lane is
never mixed up with `uav-1` in another. The replay bar at the bottom seeks every
view together. Paired lanes from one experiment generation share one clock;
independent recordings keep their own clocks.

The map controls are: drag to orbit, Shift-drag (or right-drag) to pan, scroll
to zoom, and the Fit view, Top view and Follow selected UAV buttons. With the map
focused, the keys are the arrows (orbit), Shift and arrows (pan), `+`/`-` (zoom),
`F` (fit) and `T` (top view). Orbiting by hand turns Follow off. The Layers menu
switches supplied layers on and off, and sets clipping, point size and the
display point budget. These settings only change the view, never the data.

## What it opens
| Input | How | Notes |
| --- | --- | --- |
| Live experiment | Start one from "Start a strategy experiment" | Runs `strategy_jobs.StrategyJobs` (feature 7). One job at a time. |
| Saved experiment | "Saved experiments", or `/?run=<32-hex id>` | `strategy-race-v1` file in `mission_runs/`. |
| Recording | "Recordings", or `/?recording=<folder>` | `mission_runs/recordings/<folder>/recording.json` plus payload files. |
| Live JSONL trace | `/?trace=/recordings/<folder>/<file>.jsonl` | Same-origin only. The clock follows the newest event. |
| Imported file | "Import a file" | JSONL trace, race/experiment JSON, or `recording.json` together with its payload files. |
| Legacy lab files | "Recovery trace" and "Clearance race" buttons | `viewer_fixtures/` copies of the lab's `recovery-demo.jsonl` and `clearance-race-demo.json`. Graph-only, shown as a schematic. |

A hash such as `#/s/<simulation>/map` or `#/s/<simulation>/uav/<uav>/camera`
can follow any of the links above. Feature 9 can use these addresses to open the
viewer with a live run, a saved run or a recording.

**Stop experiment** cancels the Python job. The partial run is saved before the
final status appears. It is not a UAV mission abort. Mission Abort and Complete
only appear when they are recorded as mission events.

## Recording format (`mission-recording-v1`)
`recording.json` holds small metadata. Large clouds, grids and images are
separate payload files named in it. Payload names use lower-case letters,
digits, `-` and `_` and end in `.xyz32`, `.json`, `.jsonl`, `.png` or `.jpg`.

```text
format: "mission-recording-v1", recording_id, title, source_kind ("fixture" or "recorded"), notice
simulations[]:
  id (lower-case, digits, dashes), label, run, clock_id, clock_group (optional: shared clock), uavs[]
  events[]               team scheduler/collaboration/risk events: {time_s, event, ...}
  end_s, objective, result (optional, a strategy_race result)
  pose_stale_after_s     age at which a pose is shown as stale
  poses[]                {uav, producer, sequence, acquired_at, received_at, raw_frame,
                          shared: {frame_id, position, quaternion_xyzw} or null, reason}
                          "shared" and "reason" come from shared_mapping.accept_pose
  map: frame_id,
    clouds[]             MapSource fields + point_count, payload, encoding "float32-xyz-le", bounds
    paths[]              corrected history {uav, frame_id, stamp, upstream_revision, points [[t, x, y, z]]}
    grids[]              GridUpdate fields + payload ({"data": [-1 | 0..100, ...]})
    regions[]            {id, frame_id, min, max, source}: geometry for restriction regions
  cameras[]              {uav, camera_id, producer, topic, recorded, stale_after_s, calibration or null,
                          frames [{acquired_at, received_at, payload}]}
  registered_images[]    {id, producer, camera_id, frame_acquired_at, pose_acquired_at,
                          calibration_ref, corners_map [4 points], payload}
  transforms[]           {uav, status, chain [frames], reason}
  camera_profile, notes[]
```
Every time is `{seconds, clock_id}` on the simulation clock. Ages are only
worked out when the clock IDs match. The viewer draws a UAV marker only for a
pose that mapping placed in the map frame. A UAV without one stays in the fleet
list with the reason. A camera frustum needs calibration and a shared pose
within 0.1 s of the frame. A registered image needs all of its fields, and its
pose time must be within 0.1 s of the frame time. Cloud points show observed
surfaces; empty space is treated as unknown, not free.

## Viewer fixture
`python3 viewer_fixture.py` writes the labelled fixture recording
`mission_runs/recordings/fixture-four-room`. The server also creates it on first
start (skip this with `--no-fixture`). Its events come from
`collaboration_example` and `strategy_race`, and its poses go through
`shared_mapping.accept_pose`. The geometry is a synthetic four-room cloud, and
the camera frames are generated test patterns. The page labels all of it as a
fixture. `--points 1000000` also writes a large-cloud copy for performance checks.

## Checks
```bash
python3 -m unittest test_mission_server test_mission_launchers test_mission_live
python3 -m unittest test_dashboard_browser   # needs: pip install playwright; playwright install chromium
```
The browser tests open the page in headless Chromium and work through the main
journeys. They are skipped when Playwright is missing.

## Limits
- No ROS recorder or live adapter writes `mission-recording-v1` yet, so there are no
  live 3D clouds, poses or camera frames. The 3D map, cameras, occupancy and
  registered-image layers have only been checked with the fixture.
- The inspected ROS 3D-LiDAR drone has no camera. `/map/cloud` has no map
  revision and is stamped when it is published. Registered imagery needs a
  mapping/perception producer.
- Strategy-race lanes are mock missions with no poses or geometry. They show
  "3D map not recorded" and keep the event, fleet and task views.
- The 3D view uses plain WebGL with no external library; nothing needs to be
  installed. Without WebGL it falls back to a slower 2D drawing with a smaller
  point budget.
