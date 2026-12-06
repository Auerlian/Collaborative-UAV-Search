# Collaborative UAV Search — Group 4

A shared robotics workspace with a basic Gazebo drone and a standalone MA52
Mission Planner demo.

## Setup

Use Ubuntu 24.04 with ROS 2 Jazzy already installed. Run everything from this folder.

```bash
source /opt/ros/jazzy/setup.bash
```

```bash
python3 setup_env.py --verify-all
```

`setup_env.py` installs the missing APT and Python packages, clones and builds PX4-Autopilot in the folder above
this one, builds MicroXRCEAgent and the `ros2_ws` workspace, and sets up the YOLO environment and detector weights. If an APT package is
missing it asks for your password once. `start.py` and Mission Control run the same checks when they start (skip
them with `--skip-setup`). [Setup requirements](documentation/SETUP_REQUIREMENTS.md) lists every dependency and how
to install each one by hand.

In every new terminal, source ROS and the workspace:

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
```

Start the simulation: Gazebo, PX4 SITL and the ROS bridge, with one drone (`drone_1`):

```bash
python3 start.py
```

- `--drones N` starts 1 to 5 drones, named `drone_1` to `drone_N`.
- Gazebo runs without a window. Add `--enable-gui` to open the Gazebo GUI.
- On a machine without a usable GPU, `start.py` switches to software rendering at 0.2× real time with a lighter
  lidar. `--cpu-mode` forces this.
- Ctrl+C closes the simulator, PX4 and the bridge.

Keep the same `ROS_DOMAIN_ID` in every terminal of one run; use different IDs for simultaneous team tests.

To fly the drones, start the SLAM stack and the flight node as set out in
[Drone flight](documentation/DRONE_FLIGHT.md). It gives the start-up order for one drone and for several.

`world.sdf` is not in Git, so a fresh clone has none. Without it, `start.py` falls back to the small test room
in `px4_demo/test_room.sdf`. To fly in a generated building with rooms, furniture and hidden targets, generate
a world first:

```bash
python3 generate_world.py --seed 7 --output world.sdf
```

Mission Control generates the world itself, so this step is only needed when running `start.py` directly.
[World generation](documentation/WORLD_GENERATION.md) explains the options.

## Documentation

| Document | What it covers | Main command |
| --- | --- | --- |
| [Setup requirements](documentation/SETUP_REQUIREMENTS.md) | Every dependency, and how to install each by hand | `python3 setup_env.py --verify-all` |
| [Mission Control](documentation/MISSION_CONTROL.md) | The browser dashboard that launches, monitors and replays every demo and mission | `python3 mission_server.py --open` |
| [Drone flight](documentation/DRONE_FLIGHT.md) | The `drone_flight` package: start-up order, 3D-VFH navigation, adaptive speed and Bayesian tuning | `ros2 run drone_flight drone_flight --n-drones 1` |
| [SLAM usage](ros2_ws/SLAM_USAGE.md) | The 3D LiDAR SLAM stack for one or several drones, with the shared point cloud and OctoMap | `ros2 launch slam_backend slam_stack.launch.py` |
| [PX4 waypoint demo](px4_demo/README.md) | PX4 SITL with the x500, 3D LiDAR and camera in a test room | See the README |
| [World generation](documentation/WORLD_GENERATION.md) | Running the world generator: options, output, and sharing worlds | `python3 generate_world.py --seed 7 --output world.sdf` |
| [World constraints](documentation/WORLD_CONSTRAINTS.md) | The rules the generator follows, and what it doesn't enforce yet | — |
| [Capturing a dataset](documentation/CAPTURE_DATASET_USAGE.md) | Capturing labelled images from generated worlds for the detector | `python3 capture_dataset.py targets` |
| [Mission Planner](mission_planner_handoff/README.md) | The MA52 Mission Planner and computer vision handoff | See the README |
| [Shared mission records](documentation/MISSION_MODELS.md) | The mission record fields and their checks | `python3 mission_example.py` |
| [Shared mapping](documentation/SHARED_MAPPING.md) | Shared map inputs and rules | `python3 mapping_example.py` |
| [Task assignment](documentation/TASK_ASSIGNMENT.md) | Task eligibility, ordering and cancellation | `python3 task_assignment_example.py` |
| [Role assignment](documentation/ROLE_ASSIGNMENT.md) | Fixed and dynamic Explorer/Finder roles | `python3 role_assignment_example.py` |
| [Multi-agent collaboration](documentation/COLLABORATION.md) | Sightings, teammate checks, message priority and mission signals | `python3 collaboration_example.py` |
| [Risk management](documentation/RISK_MANAGEMENT.md) | Restrictions, incidents and rescuing a lost UAV | `python3 risk_example.py` |
| [Saved experiments](documentation/STRATEGY_RACE.md) | Replaying saved strategy races, fleet experiments and Gazebo missions in Mission Control | `python3 mission_server.py --open` |
| [Integration status](documentation/INTEGRATION_STATUS.md) | A checkpoint record (21 November 2026) of what had been validated and what was still to integrate | — |

## MA52 Mission Planner and Computer Vision

Start with the [Mission Planner README](mission_planner_handoff/README.md) for setup
and [start_search.sh](mission_planner_handoff/start_search.sh) for the single-room Gazebo demo.
The [Computer Vision README](mission_planner_handoff/Computer_Vision/README.md) covers the
standalone detector and ROS 2 adapter.

Download the source ZIP and the complete demonstration ZIP with its scene and
model checkpoint from the [team release](https://github.com/Auerlian/Collaborative-UAV-Search/releases/tag/mission-planner-final-2026-11-27).
See the [validation report](mission_planner_handoff/docs/VALIDATION_REPORT.md)
for results and the [integration boundaries](mission_planner_handoff/docs/INTEGRATION_BOUNDARIES.md)
for the team interfaces.

## World generation

Run `python3 generate_world.py --seed 7 --output world.sdf`, then `python3 start.py --world world.sdf`, to fly in a generated building with furniture and hidden targets.
[World generation](documentation/WORLD_GENERATION.md) explains the options, the output and how to share a world. [World constraints](documentation/WORLD_CONSTRAINTS.md) lists the rules the generator follows.

## Shared mission records

Run `python3 mission_example.py` to save and reload a small mock mission.
[Shared mission records](documentation/MISSION_MODELS.md) explains the fields and checks.

## Shared mapping

Run `python3 mapping_example.py` to replay mock poses, map updates and room activity.
[Shared mapping](documentation/SHARED_MAPPING.md) explains the inputs and rules.

## Task assignment

Run `python3 task_assignment_example.py` to assign two mock tasks to three mock UAVs, with one cancel and retry.
[Task assignment](documentation/TASK_ASSIGNMENT.md) explains the eligibility, ordering and cancellation rules.

## Role assignment

Run `python3 role_assignment_example.py` to run one mock search with fixed roles and with the dynamic Explorer/Finder rule.
[Role assignment](documentation/ROLE_ASSIGNMENT.md) explains the role rules, requested versus applied roles and the behaviour limits.

## Multi-agent collaboration

Run `python3 collaboration_example.py` to play a mock teammate handoff and a mock contact gap followed by an abort.
[Multi-agent collaboration](documentation/COLLABORATION.md) explains sightings, teammate verification, message priority, reconnects and the Start/Abort/Complete signals.

## Risk management and rescue

Run `python3 risk_example.py` to play a mock doorway with two blockers and a mock lost UAV that is investigated from a safe point and then recovered by an operator.
[Risk management](documentation/RISK_MANAGEMENT.md) explains the restrictions, incident states, clearance rules and what is mocked.

## Strategy races

Open [saved strategy and fleet experiments](documentation/STRATEGY_RACE.md) in Mission Control to replay past results.

## Mission Control

Run `python3 mission_server.py --open` (or double-click `Launch Mission Control.command` on macOS). The home page has one button per demo (world and dataset, vision, room search, SLAM, PX4 navigation, fleet coordination and the combined dashboard). It also opens saved runs for replay.
[Mission Control](documentation/MISSION_CONTROL.md) explains the views, input formats, the labelled viewer fixture and the limits.

## ROS topics

Replace `drone_0` with `drone_1` or `drone_2` when using three drones.

| Topic | Message | Use |
| --- | --- | --- |
| `/drone_0/cmd_vel` | `geometry_msgs/msg/Twist` | Velocity command to Gazebo's controller; linear x/y/z and yaw rate. |
| `/drone_0/enable` | `std_msgs/msg/Bool` | Enable / disable motors. |
| `/drone_0/scan` | `sensor_msgs/msg/LaserScan` | Raw 2D lidar. |
| `/drone_0/image` | `sensor_msgs/msg/Image` | Raw 320 × 240 RGB camera. |
| `/evaluation/drone_0/ground_truth` | `nav_msgs/msg/Odometry` | Exact simulator pose, for tests and evaluation only. |
| `/clock` | `rosgraph_msgs/msg/Clock` | Simulation time. |

There is no estimated odometry, TF tree or SLAM yet. The localisation owner must
add those; do not present ground truth as a localisation estimate. The test script
is a diagnostic controller, not the project's autonomous flight implementation.

Check sensors with `ros2 topic hz /drone_0/scan` and `ros2 topic hz /drone_0/image`.

## Where each person starts

These proposed responsibilities follow the group proposal. Confirm them together
before starting; the starter does not contain the future components listed below.

| Owner | Area | First useful result | Main boundary |
| --- | --- | --- | --- |
| Abdal Suleiman | Drone model, flight and safety | One drone takes off, reaches a supplied waypoint, stops and lands. | Owns `drone.sdf` and the flight node; only this node sends velocity commands. |
| Ahmad Suleiman | Localisation and shared mapping | Publish estimated pose and TF, then a lidar map for one drone. | Owns odometry, SLAM and map composition; documents coordinate frames. |
| Alex Burnet | Environment | Everyone can run the same room, obstacles and target positions. | Owns `world.sdf`; keep a fixed baseline before adding generated worlds. |
| Ruixin Ma | Computer vision | Detect the pink block from camera pixels and publish a detection. | Owns detector and camera calibration; no simulator labels or true target coordinates as detector inputs. |
| Jiahe Fan | Search planning | Choose a reachable unexplored location from a map. | Owns frontier extraction and search scoring; proposes goals rather than flying drones. |
| James Lapslie | Fleet coordination and integration | Assign different goals to drones, track status and reassign work after a failure. | Owns assignment and launch integration in `start.py`; does not duplicate flight or search algorithms. |

Keep each new area in one small module initially. Add files when the functionality
needs them, rather than creating empty packages for every planned feature.

## Interfaces to agree before integration

The topics above are already present. The topics below are a proposed contract
for future work, not implemented functionality. Use metres and radians. Treat
`map` as the agreed shared planning frame once localisation provides it.

| Producer → consumer | Proposed interface | Meaning |
| --- | --- | --- |
| Localisation → flight, search, coordination | `/drone_i/pose_estimate`, `nav_msgs/msg/Odometry` | Estimated pose in the shared planning frame. Localisation also owns the sensor TF tree. |
| Mapping → flight, search, coordination | `/map`, `nav_msgs/msg/OccupancyGrid` | Shared map, initially from one drone. |
| Vision → target tracking | `/drone_i/detections`, `vision_msgs/msg/Detection2DArray` | Image-space detections with frame, timestamp and score. Converting pixels to world locations needs a separately agreed depth / target-plane assumption. |
| Search → coordination | `/search/candidates`, `geometry_msgs/msg/PoseArray` | Candidate viewpoints in the shared planning frame. Keep scores in-process at first or agree a scored message when needed. |
| Coordination → flight | `/drone_i/goal`, `geometry_msgs/msg/PoseStamped` | Assigned position and heading. |
| Flight → coordination | `/drone_i/status`, `std_msgs/msg/String` | Repeated heartbeat: READY, MOVING, REACHED, BLOCKED or HOLD. Agree rate and timeout together. |

Use `use_sim_time:=true` for simulation nodes. Agree the odometry source, TF
ownership and map alignment before multiple drones use one map. Known starting
pads are a reasonable first alignment assumption if documented. Ground truth
remains on `/evaluation/*` for diagnostics and evaluation only.

## Team workflow

1. Everyone clones this repository and reproduces the take-off test unchanged.
2. Create one issue for a small task, with one owner and a clear pass condition.
3. Start a branch from the latest `main`, for example `flight/waypoints`,
   `slam/pose`, `world/room`, `vision/pink-target`, `search/frontiers` or
   `coordination/assignments`.
4. Commit working steps with descriptions of what changed. Push your branch and
   open a pull request into `main`; ask another teammate to review it.
5. Include the command you ran, its result and any limitations in the pull request.
   James checks integration when launch files or shared interfaces change.
6. Merge after review and a relevant simulation check. Keep `main` runnable;
   avoid direct pushes and force pushes to it. This is a team convention unless
   repository rules are configured separately.

Basic branch workflow:

```bash
git switch main
git pull --ff-only
git switch -c vision/pink-target
# Make and test your changes.
git add your_changed_file.py
git commit -m "Detect pink target in camera images"
git push -u origin vision/pink-target
```

Open the pull request on GitHub. Before the next task, update `main` and make a
new branch. Coordinate changes to `start.py`, `world.sdf`, `drone.sdf` and topic
names before editing them in parallel. Do not commit build folders, bags or videos;
agree a separate location for large recorded data. Document external assets and
AI assistance in the work they supported.

## Integration milestones

1. **Baseline:** all six members can launch and test the unchanged starter.
2. **Single drone:** estimated pose and map, waypoint flight, and an image-based
   detection work separately, then together. Search selects a goal and flight reaches it.
3. **Three drones:** namespaces and map alignment are correct; the coordinator
   assigns different goals and handles repeated target detections.
4. **Recovery and evaluation:** stop one drone, show reassignment, and compare
   one-drone versus three-drone search on the same fixed worlds. Record completion
   time, targets found, collisions and localisation error across repeated runs.

Meet briefly each week to demonstrate current code from `main`, integrate one
small change at a time and agree the next tasks. Keep advanced environments,
moving targets and learning-based search until the basic mission works.

To try a different compatible SDF, run `python3 start.py --model /absolute/path/drone.sdf`.
The replacement must use the `drone_0` model / topic naming convention and supply
the same sensor topics and velocity / enable interface. Put a model-level pose in
the SDF. Use absolute mesh paths or configure GZ_SIM_RESOURCE_PATH for external assets.
An arbitrary imported drone may need a different controller or bridge; importing
its appearance alone does not make it fly. Keep any imported asset's licence.

The drone physics and controller settings were extracted from the existing team
MVP (`hs_worlds/gen_world.py`, commit 3976ba1). The mesh and simulated detector
were removed. ROS 2 / Gazebo provide the simulator, bridge and low-level controller;
this is not a PX4 integration. AI assistance was used to prepare this starter.

Verified in the existing Ubuntu / Jazzy / Harmonic VM: the vertical flight test
passed for drone 0 in the one-drone setup and drone 2 in the three-drone setup.
Camera images and lidar scans were received from all three drones. GUI operation
and other imported drone models have not been checked in this starter.

## Third-Party Attributions & Licenses

First-party project code is licensed under `Apache-2.0` (with `ros2_ws/src/drone_slam_sim` under `MIT`), and file-level licensing across the repository is tracked via [`.reuse/dep5`](.reuse/dep5) and [`LICENSES/`](LICENSES/).

The following upstream open-source repositories, libraries, and assets are used or vendored in this project:

| Component | Location / Scope | Upstream Source | License |
|---|---|---|---|
| **FAST_LIO_ROS2** | `ros2_ws/src/FAST_LIO_ROS2/` | HKU-MARS Lab (`FAST_LIO_ROS2`, LOAM) | `GPL-2.0-only` *(see `LICENSE`; `package.xml` lists `BSD`)* |
| **ikd-Tree** | `ros2_ws/src/FAST_LIO_ROS2/include/ikd-Tree/` | `hku-mars/ikd-Tree` | `GPL-2.0-only` |
| **IKFoM_toolkit** | `ros2_ws/src/FAST_LIO_ROS2/include/IKFoM_toolkit/` | The University of Hong Kong (Dongjiao HE) | `BSD-3-Clause` |
| **matplotlib-cpp** | `ros2_ws/src/FAST_LIO_ROS2/include/matplotlibcpp.h` | `lava/matplotlib-cpp` | `MIT` |
| **Micro-XRCE-DDS-Agent** | `ros2_ws/src/Micro-XRCE-DDS-Agent/` | eProsima | `Apache-2.0` |
| **px4_msgs** | `ros2_ws/src/px4_msgs/` | `PX4/px4_msgs` (`1.17.0`) | `BSD-3-Clause` |
| **PX4-Autopilot** | External clone (`../PX4-Autopilot`, `v1.17.0`) & `models/x500_06`, `models/x500_base_06`, `models/gimbal_06` | `PX4/PX4-Autopilot` | `BSD-3-Clause` |
| **Ultralytics YOLO** | Python runtime (`.venv-yolo`) | Ultralytics | `AGPL-3.0` |
| **PyQt5** | Python GUI / tests (`mission_planner_handoff`) | Riverbank Computing | `GPL-3.0` |
| **Poly Haven Props** | `models/props/` | [Poly Haven](https://polyhaven.com) (see [`models/props/CREDITS.md`](models/props/CREDITS.md)) | `CC0-1.0` |
| **Gazebo Fuel Models** | Downloaded at runtime by Gazebo | OpenRobotics & GoogleResearch (see [`models/props/CREDITS.md`](models/props/CREDITS.md) and [`MA52_CV_LICENSES_AND_SOURCES.md`](mission_planner_handoff/docs/MA52_CV_LICENSES_AND_SOURCES.md)) | `CC-BY-4.0`, `CC0-1.0`, `CC-BY-NC-4.0` |

Additional Python (`torch`, `torchvision`, `numpy`, `scipy`, `open3d`, `gtsam`, `opencv-python`, `scikit-optimize`, `matplotlib`, `pyyaml`, `playwright`, `Pillow`, etc.) and ROS 2 Jazzy / Gazebo Harmonic APT dependencies are documented in [`documentation/SETUP_REQUIREMENTS.md`](documentation/SETUP_REQUIREMENTS.md).
