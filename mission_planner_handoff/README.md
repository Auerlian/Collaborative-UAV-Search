# Collaborative UAV Search — Mission Planner

This handoff runs one UAV in the team's MA52 indoor Gazebo simulation. The operator launches from the fixed RGB camera window, starts a room search and can take back control. The planner records which inspectable room cells have been observed and proposes camera viewpoints. RViz displays the environment, room coverage, search priorities, current viewpoint and available target observations.

## Install on Ubuntu

Use Ubuntu 24.04, ROS 2 Jazzy desktop, Gazebo Harmonic and an interactive OpenGL desktop. A supported NVIDIA driver and a CUDA-enabled GPU are recommended for the demonstrated inference rate. The tested setup used a laptop RTX 3070. Use ROS's system Python 3.12. Starting from an Ubuntu installation with the official ROS 2 Jazzy apt repository already configured:

```bash
sudo apt update
sudo apt install ros-jazzy-desktop ros-jazzy-ros-gz ros-jazzy-tf2-ros python3-venv python3-pyqt5 python3-pil python3-opencv python3-numpy python3-scipy python3-matplotlib python3-yaml python3-pytest patch x11-utils
bash handoff/tools/setup.sh
```

Request **Ma_EnvGen_52People_20261115** from the environment maintainer and **best_optimized.pt** from the vision or Mission Planner maintainer. Supply the full scene directory and the checkpoint file you received. These commands verify the source hashes, install the 434 scene files and reproduce the exact validated UAV from the scene provider's original. No pre-seeded Gazebo Fuel cache is needed for MA52. To provision a separately trained generated-world checkpoint, add `--chameleon-weights "/path/to/chameleon_best.pt"`; its SHA-256 is recorded at install time, and it is installed separately from the hash-pinned MA52 checkpoint.

```bash
python3 handoff/tools/provision.py --scene "/path/to/Ma_EnvGen_52People_20261115" --weights "/path/to/best_optimized.pt" --chameleon-weights "/path/to/chameleon_best.pt"
bash start_search.sh
```

Use `bash start_search.sh --scene generated` for the generated-world search path. It selects `model_weights/chameleon_best.pt` unless an explicit `--weights` option is supplied. The generated-world candidate still needs Gazebo camera validation before it is accepted for a mission.

The default ROS domain is 73. Close any existing project instance normally first, or configure a separate ROS domain **and** Gazebo partition in `current_others/project_config.json` before running an isolated validation. Wait for `MANUAL READY`. Click the camera window, press **T**, wait for a stable hover, then press **H** to search room 0.

| Input | Action |
|---|---|
| T / L | Take off / controlled landing |
| W / A / S / D | Move forward / left / backward / right |
| Q / E | Yaw |
| R / F | Ascend / descend |
| M | Toggle keyboard and mouse yaw; hold the right mouse button and drag horizontally in mouse mode |
| G | Go to the next recommended viewpoint |
| H | Start, pause or resume search in the current room |
| X | Cancel automatic movement |
| Space | Save the original RGB image |
| Esc | Release controls |

The MA52 launch remains the default. The generated-world launch uses the shared room-search flow with the generated-world map adapter and selectable detector checkpoint. Legacy environment-generation, training and dataset capture workflows require their original project assets.

Press **L** for a controlled landing. Use **Ctrl+C** in the launch terminal to stop the system. Leave the terminal running through the landing confirmation and child-process cleanup. The existing `bash run_ma52.sh` and `bash mission_planner/view.sh live` are separate debug entry points. Use them in place of the combined launcher when debugging.

## Test and inspect results

Primary run artifacts are under `mission_planner/outputs/search_*/` and `mission_planner/outputs/auto_room_runs/`. Captures go into a new `raw_photo/session_*/`. Simulation records go into `current_others/logs/`. When the terminal reports room completion, RViz shows the measured coverage and the camera displays a small completion badge. Paths retained in historical measurements describe the original workstation. Live nodes resolve the current checkout. Additional historical data are needed only for the original regression suite's migration/identity checks. Obtain the 49 named files from the authorized original assignment directory before running the complete suite.

```bash
python3 handoff/tools/provision.py --regression-source "/path/to/authorized/assignment"
source /opt/ros/jazzy/setup.bash
QT_QPA_PLATFORM=offscreen PYTHONPATH="$PWD/human_scene_import/dataset_capture:${PYTHONPATH:-}" \
  /usr/bin/python3 -m pytest -q mission_planner/tests target_mapping/tests current_others/tests human_scene_import/dataset_capture/test_parallel_batch.py
```

## Engineering status

The map uses Gazebo SDF geometry and the pose uses Gazebo diagnostic ground truth. Single-room geometric coverage has been demonstrated. Three-UAV task allocation, unknown-space navigation, online obstacle avoidance and a SLAM-derived map/pose are future integrations. Exposure records may repeatedly observe the same figure. Reliable unique-human 3D localization and human recall remain unvalidated.

- [Mission Planner design, experiments and team acceptance tests](MISSION_PLANNER_HANDOFF_EN.md)
- [ROS 2 interface contracts](MISSION_PLANNER_INTERFACES_EN.md)
- [Validation summary](handoff/VALIDATION_SUMMARY.md)
- [Runtime asset sources, version pins and permissions](handoff/ASSET_SOURCES.md)
- [Delivered file purposes and hashes](handoff/FILE_MANIFEST.txt)
- [GitHub contribution guide in Chinese](GITHUB_UPLOAD_GUIDE_ZH.md)
