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
python3 -m unittest test_mission_server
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
