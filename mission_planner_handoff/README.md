# Mission Planner for Collaborative UAV Search

The current mission planner is validated in a single-room simulation using SDF-derived environment geometry and simulation ground-truth pose. The planner selects observation goals and maintains search coverage. The final system must obtain mapping, localisation and navigation services from the corresponding team modules.

The planner indexes a room in height bands, checks free/occupied cells and optical visibility, credits observations from fresh stamped images, ranks candidate viewpoints, and replans after observations. The waypoint executor negotiates motion authority with the supervisor, closes the room only after a verified coverage and stop response, and restores manual control. [Architecture and algorithms](MISSION_PLANNER_HANDOFF_EN.md) · [Actual and proposed ROS 2 interfaces](MISSION_PLANNER_INTERFACES_EN.md)

## Install

Use Ubuntu 24.04 and Python 3.12 on a desktop capable of running Gazebo Harmonic and RViz. From the extracted directory, after configuring the official ROS 2 Jazzy apt repository:

```bash
sudo apt install ros-jazzy-desktop ros-jazzy-ros-gz ros-jazzy-tf2-ros python3-venv python3-pyqt5 python3-pil python3-opencv python3-numpy python3-scipy python3-matplotlib python3-yaml python3-pytest patch x11-utils
bash handoff/tools/setup.sh
```

The setup uses Torch 2.7.1, torchvision 0.22.1, CUDA 11.8 wheels and Ultralytics 8.4.213. It installs Python packages into a local system-site-packages virtual environment. A network connection may be required for the system packages and wheels. Use a compatible NVIDIA driver for the measured GPU setup.

## Runtime assets

- The **full demo ZIP** already includes the pinned MA52 environment, original assets, horizontal-camera UAV and the production checkpoint at `model_weights/best_optimized.pt`. It also carries the earlier stand-alone CV adapter under `Computer_Vision/`, configured to share that checkpoint. Run it with the same inference Python.
- The **GitHub Ready ZIP** is a source export. Obtain the full demo or request the exact pinned MA52 directory (**Ma_EnvGen_52People_20261115**) and checkpoint (**best_optimized.pt**) from the environment and vision maintainers. For a source-only checkout, run `python3 handoff/tools/provision.py --scene /path/to/Ma_EnvGen_52People_20261115 --weights /path/to/best_optimized.pt`. The provisioner verifies hash identity, installs the 434 scene files and produces the verified horizontal UAV from the original scene model; no pre-seeded Gazebo Fuel cache is needed. The earlier trimmed standalone MA52 export has a different manifest and does not satisfy this planner adapter by itself.
- To provision a separately trained generated-world checkpoint as well, add `--chameleon-weights /path/to/chameleon_best.pt`. Its SHA-256 is recorded at install time, and it is installed separately from the hash-pinned MA52 checkpoint.
- See [asset sources, versions and hashes](handoff/ASSET_SOURCES.md). The full demo includes assets intended for authorized team use. Follow the underlying terms when copying it beyond that group. The scene starts from the bundled geometry without fetching models from the developer's Fuel cache.

## Launch the demo

```bash
sha256sum --quiet -c SHA256SUMS.txt
bash start_search.sh
```

Wait for `MANUAL READY`, focus the camera, press **T** and let the vehicle reach its hover before pressing **H** for a full room search. The default common ROS domain is 73. Close the run after a confirmed landing, or interrupt the launcher to request supervised cleanup. The camera and RViz work from the same simulation. To run an isolated validation beside another project instance, configure a separate ROS domain **and** Gazebo partition in `current_others/project_config.json` first.

Use `bash start_search.sh --scene generated` for the generated-world search path. It selects `model_weights/chameleon_best.pt` unless an explicit `--weights` option is supplied. The generated-world candidate still needs Gazebo camera validation before it is accepted for a mission.

| Keys | Effect |
| --- | --- |
| T / L | Take off / controlled landing |
| W A S D / R F / Q E | Translate horizontally / ascend and descend / yaw |
| M / right drag | Toggle integrated yaw mode / yaw the UAV in mouse mode |
| G / H | Execute one fresh recommended viewpoint / start, pause or resume a room search |
| X / Esc / Space | Cancel automatic motion / release inputs / save original RGB |

The MA52 launch remains the default. The generated-world launch uses the shared room-search flow with the generated-world map adapter and selectable detector checkpoint. Legacy environment-generation, training and dataset capture workflows require their original project assets.

Run outputs are under `mission_planner/outputs/search_*/` and `mission_planner/outputs/auto_room_runs/`. The source ZIP retains a small selection of measured results. The defence video is delivered separately by the project team under the filename `Mission_Planner_Defence_60s.mp4`.

## Use planning without the keyboard UI

Provision the pinned scene first. Run `python3 -m mission_planner.demo map --out /tmp/ma52-map` for the offline room geometry and candidate inventory. The importable `region_map`, `observation_map`, `viewpoint_planner` and `room_coverage` modules implement the planning primitives. Consume the resulting observation and goal data with your own adapter. `mission_planner/view.sh snapshot FILE` can display a compatible planner snapshot. The current live planner and waypoint executor still require the stamped simulation observation and supervisor contracts. [Integration boundaries](docs/INTEGRATION_BOUNDARIES.md)

## Validate

```bash
source /opt/ros/jazzy/setup.bash
export QT_QPA_PLATFORM=offscreen
python3 -m pytest -q mission_planner/tests target_mapping/tests -k "not test_session_identity"
```

The quick command excludes the historical run-identity case until its fixtures are provisioned. The complete historical suite additionally needs 49 digest-pinned fixtures, including older scene/migration data, available from the original testing archive. These are optional for runtime. Install only those files with `python3 handoff/tools/provision.py --regression-source /path/to/authorized/regression-inputs`, using the layout in `handoff/legacy_regression_files.json`. Then run the full command below.

```bash
PYTHONPATH="$PWD/human_scene_import/dataset_capture:$PYTHONPATH" \
  python3 -m pytest -q mission_planner/tests target_mapping/tests current_others/tests human_scene_import/dataset_capture/test_parallel_batch.py
```

See the [final validation report](docs/VALIDATION_REPORT.md) for the current flight, clean extraction and test counts. Room coverage measures geometric observation. Detection events can repeat a single person. Reliable human 3D localisation, cross-room planning, SLAM, dynamic-obstacle navigation and multi-UAV task allocation are outstanding.
