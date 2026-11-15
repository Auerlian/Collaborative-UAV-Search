# UAV Search: Gazebo, ROS 2 and YOLO26n

One-drone manual flight with a fixed horizontal 640×480 RGB camera, CameraInfo / optical TF, and the team's trained single-class YOLO model (`0: game_figure`). This handoff is meant for Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic and Python 3.12. An NVIDIA GPU can accelerate inference; CPU is supported but its real-time speed has not been validated.

## Important: MA52 scene supplied separately

The archive deliberately excludes the MA52 world, 52 person meshes and all associated furniture/texture resources. Their complete public redistribution permissions have not been established; one refrigerator is labelled CC BY-NC 4.0 and other assets have no clear local license. Obtain the original `Ma_EnvGen_52People_20261115` package privately from the project owner under permission before running this demo. See `reports/asset_licenses.md`. An archive without the separately obtained scene **cannot start the MA52 Gazebo demo**.

After copying the separately obtained directory to your machine, install its 434 checksum-verified files using:

```bash
cd ~/uav_search_yolo
python3 scripts/install_scene.py --source /path/to/Ma_EnvGen_52People_20261115
```

The installer checks paths, rejects symlinks, verifies all checksums before copying and refuses to overwrite an installed scene. The local scene directory is ignored by Git. Install and run under an ASCII-only path such as `~/uav_search_yolo`, since Gazebo Harmonic can fail to resolve some non-ASCII resource paths. During launch the scene is copied to a temporary ASCII path; the original scene is not modified.

## System setup

Install [ROS 2 Jazzy on Ubuntu](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html). Once the ROS repository is configured, the [official Gazebo ROS guide](https://gazebosim.org/docs/harmonic/ros_installation/) recommends the Jazzy/Harmonic vendor pairing. Install the system prerequisites with your package manager (the project setup script itself never uses sudo):

```bash
sudo apt update
sudo apt install ros-jazzy-ros-gz python3.12-venv python3-numpy python3-yaml python3-pil python3-pyqt5
source /opt/ros/jazzy/setup.bash
gz sim --help
ros2 pkg prefix ros_gz_bridge
```

Ensure Python 3.12 system packages provide rclpy, NumPy, PyYAML, Pillow and PyQt5. Use an NVIDIA driver compatible with CUDA 11.8 when using CUDA; no Windows CUDA or system Python is packaged here.

```bash
source /opt/ros/jazzy/setup.bash
bash scripts/setup.sh
bash scripts/verify.sh
```

`setup.sh` creates `.venv-yolo` with system site packages and installs Ultralytics 8.4.213 and PyTorch 2.7.1 / torchvision 0.22.1 from the CUDA 11.8 wheel index. It does not use sudo. If Ubuntu reports that `ensurepip` is unavailable, install the system venv package using your usual OS package manager and rerun setup. CPU users may install the official CPU wheels instead; use an explicitly compatible torch/torchvision pair. Do not replace ROS system Python.

`verify.sh` checks scene and model hashes, camera configuration and actual model loading/inference. It uses a generated black image by default. To inspect model predictions on an authorized local image:

```bash
bash scripts/verify.sh --image /path/to/authorized_image.png
.venv-yolo/bin/python -c 'import torch,ultralytics; print(torch.__version__, torch.version.cuda, torch.cuda.is_available(), ultralytics.__version__)'
sha256sum models/best.pt models/best_optimized.pt
```

Expected `models/best.pt` SHA-256: `e06a3c9ed4f9b9572dfb634a10160a9df6354708ae0dd350948f8e73c89dd97f`. This is the original custom 80-epoch checkpoint. The default is the fine-tuned `models/best_optimized.pt` (SHA-256 `bab589d77e071c0ae12cc046b619849f9b6cd02db8c9e6d92566dba3ab5fa30d`); select the original explicitly with `--weights models/best.pt` if needed. Model selection via `--weights /path/to/model.pt`; `--conf 0.25`, `--device auto|0|cpu`, `--imgsz 640` and `--detect-fps` can be passed to the run command. Do not replace it with the official untrained-for-this-task `yolo26n.pt`.

## One-command operation

```bash
bash scripts/run.sh
```

Wait for the Gazebo scene/clock/RGB/supervisor checks and `[YOLO] ... READY`. Click the camera window. `T` takes off; `W/S/A/D` translate; `R/F` change altitude; `Q/E` yaw. Press `M` to switch to right-mouse horizontal drag for body yaw and press `M` again to return to Q/E. `X` clears motion, `Esc` releases input, and `Space` saves the current raw camera frame. `L` requests controlled landing.

Land first and wait for `STOPPED` and motors disabled before exiting the window or pressing Ctrl+C. If a window closes while airborne the manager requests a controlled landing and waits for confirmed stop; if it cannot confirm landing it reports the condition and keeps the simulator running. This is a simulation test, not approval for real-world flight.

`raw_photo/session_*/images/` holds raw RGB PNG; `previews/` contains overlays. Metadata and `detections.jsonl` carry matching image timestamps, world/model hashes and pose. Pose source is `gazebo_ground_truth`, not SLAM. Images, logs and local scene files are gitignored. The detector output is a 2D confidence score, not a probability that a room contains a person.

The individually debuggable commands, each in a separate terminal sourced with ROS, remain available:

```bash
python3 main.py simulate --scene ma52 --drones 1
python3 main.py keyboard --drone 0
python3 main.py capture --drone 0 --detect
python3 main.py mouse --drone 0
```

The `M` toggle belongs to one-command mode; stop the standalone mouse client with Ctrl+C to restore Q/E. MA52 currently supports one drone only. Avoid crossing rooms until route safety is separately verified.

## Interfaces and limitations

Gazebo RGB is `/drone_0/image`, `rgb8`, 640×480 at 10 Hz. CameraInfo `/drone_0/camera_info`; static TF: `drone_0/base_link` → `drone_0/camera_sensor_frame` → `drone_0/camera_optical_frame`. Nominal HFOV 1.2 rad, pitch relative to body 0, clip 0.1–30 m. A fixed camera follows body pitch/roll; it is not world-stabilized. The detector handles rgb8/bgr8 input, uses a bounded latest-frame worker, and marks stale/error frames rather than reusing stale boxes.

The original model has a known ceiling-lamp false positive. The fine-tuned default reduced this in a small held-out scene test; further review and testing remain necessary. See `reports/model_comparison.md`. This package does not contain a training dataset, a SLAM system, real-flight control or multi-UAV coordination.

For package test details and provenance see `reports/package_validation.md` and `manifest.json`. Check rights and project-owner permission before public distribution. Ultralytics YOLO26 is provided under AGPL-3.0 and enterprise options; consult https://docs.ultralytics.com/models/yolo26/ and https://www.ultralytics.com/license. The source project and the separately obtained assets may have additional copyright conditions; this handoff does not assign them a license.
