# Setup Requirements & Manual Installation Guide

This document lists all system packages, Python dependencies, external repositories, compiled binaries, and model assets required to run **Collaborative UAV Search** and **Mission Control** (`python3 mission_server.py --open`) on **Ubuntu 24.04 (Linux / WSL2)** with **ROS 2 Jazzy**.

## Automatic Setup (Recommended)

Running Mission Control from an interactive Linux terminal automatically checks and installs all requirements below (including cloning `PX4-Autopilot` `v1.17.0` into `../PX4-Autopilot`, building `MicroXRCEAgent` with `-j 2`, building `ros2_ws`, creating `.venv-yolo`, and downloading `chameleon_best.pt`):

```bash
python3 mission_server.py --open
```

- If any APT packages are missing, `sudo` will prompt for your password once in the terminal.
- Pass `--skip-setup` to bypass dependency checks (e.g., for replay-only mode): `python3 mission_server.py --open --skip-setup`.

The sections below document every requirement and how to install each one manually.

---

## Summary of Requirements

### 1. System & ROS 2 Jazzy APT Packages
- `ros-jazzy-desktop` — ROS 2 Jazzy core, `rviz2`, standard messages
- `ros-jazzy-ros-gz` — Gazebo Harmonic + `ros_gz_bridge` (`gz` CLI)
- `ros-jazzy-pcl-ros` — Required to build `fast_lio` (`FAST_LIO_ROS2`)
- `ros-jazzy-pcl-conversions` — Required to build `fast_lio`
- `ros-jazzy-octomap-server` — 3D occupancy mapping (`/occupied_cells_vis_array`)
- `ros-jazzy-octomap-msgs` — OctoMap ROS 2 message types
- `ros-jazzy-octomap-rviz-plugins` — RViz2 OctoMap visualization plugin
- `python3.12-venv` — Required to create `mission_planner_handoff/.venv-yolo`
- `ccache` — Required by `PX4-Autopilot` (`make px4_sitl_default` / `idlc` build)
- `cmake`, `build-essential`, `git`, `patch` — Build and VCS tools

### 2. System Python Packages (ROS 2 Python 3.12)
*(Also managed by `setup_env.py`)*
- `numpy<2`, `scipy`, `open3d`, `gtsam`, `opencv-python`, `psutil`, `pyyaml`
- `jinja2`, `kconfiglib`, `jsonschema`, `pyros-genmsg`, `empy==3.3.4`, `catkin_pkg`, `lark`, `sympy`, `packaging`, `toml`, `cerberus`, `nunavut`, `pymavlink`, `pyulog`
- `torch` (CUDA wheel if an NVIDIA GPU is present, otherwise CPU wheel)

### 3. External Repository: PX4-Autopilot (One Directory Above Repo)
- **Repository:** `https://github.com/PX4/PX4-Autopilot.git` (branch `v1.17.0`, with submodules)
- **Location:** `../PX4-Autopilot` (one directory above `Collaborative-UAV-Search`)
- **Build target:** `make px4_sitl_default`

### 4. Micro-XRCE-DDS-Agent (Vendored in `ros2_ws/src/Micro-XRCE-DDS-Agent`)
- Installed to `~/.local/bin/MicroXRCEAgent` with shared libraries in `~/.local/lib`
- `~/.local/lib` registered with `ldconfig` so `libmicroxrcedds_agent.so.2.4` is found at runtime

### 5. ROS 2 Workspace Packages (`ros2_ws/`)
- `custom_action_interfaces`
- `px4_msgs` (synced with the active `PX4-Autopilot` `MESSAGE_VERSION`)
- `drone_measurements`
- `fast_lio` (`FAST_LIO_ROS2`)
- `drone_frontend`
- `slam_backend`
- `drone_flight`

### 6. YOLO Inference Virtual Environment (`mission_planner_handoff/.venv-yolo`)
- Created with `--system-site-packages` (so `rclpy` is accessible)
- Packages: `torch`, `torchvision`, `numpy<2`, `opencv-python`, `ultralytics`, `cffi`, `tzdata`

### 7. Model Weights (Google Drive)
- **Destination:** `mission_planner_handoff/model_weights/chameleon_best.pt`
- **Share link:** `https://drive.google.com/file/d/1nlyUfZxIoIwIZ62qdJ_KCFZi3e-V0jbI/view?usp=sharing`
- **Direct download URL:** `https://drive.usercontent.google.com/download?id=1nlyUfZxIoIwIZ62qdJ_KCFZi3e-V0jbI&export=download&confirm=t`
  *(Automatically downloaded by `setup_env.py` / `mission_server.py` if missing.)*

---

## Step-by-Step Manual Installation

Run all commands from the repository root (`Collaborative-UAV-Search`) unless noted otherwise.

### Step 1: Install System & ROS 2 Jazzy Packages
```bash
sudo apt update
sudo apt install -y \
  ros-jazzy-desktop \
  ros-jazzy-ros-gz \
  ros-jazzy-pcl-ros \
  ros-jazzy-pcl-conversions \
  ros-jazzy-octomap-server \
  ros-jazzy-octomap-msgs \
  ros-jazzy-octomap-rviz-plugins \
  python3.12-venv \
  ccache \
  cmake \
  build-essential \
  git \
  patch
```

### Step 2: Clone and Build PX4-Autopilot (One Directory Above the Repo)
```bash
cd ..
git clone --branch v1.17.0 --recursive https://github.com/PX4/PX4-Autopilot.git
cd PX4-Autopilot
make px4_sitl_default
cd ../Collaborative-UAV-Search
```
> **Note:** If `make px4_sitl_default` reports missing Ubuntu build tools on a fresh machine, run `bash ../PX4-Autopilot/Tools/setup/ubuntu.sh --no-nuttx` and retry `make px4_sitl_default`.

### Step 3: Build and Install Micro-XRCE-DDS-Agent
Use `-j 2` (or `-j 1` on low-RAM machines) to avoid running out of memory while compiling `fastrtps`. Passing `-DCMAKE_INSTALL_RPATH="$HOME/.local/lib"` embeds the shared library path directly so `sudo ldconfig` is not required:
```bash
cd ros2_ws/src/Micro-XRCE-DDS-Agent
cmake -B build \
  -DCMAKE_INSTALL_PREFIX="$HOME/.local" \
  -DCMAKE_INSTALL_RPATH="$HOME/.local/lib" \
  -DCMAKE_BUILD_WITH_INSTALL_RPATH=ON
cmake --build build -j 2
cmake --install build
cd ../../..
```

*(Optional, if built without `RPATH`)* Register `~/.local/lib` with `ldconfig`:
```bash
echo "$HOME/.local/lib" | sudo tee /etc/ld.so.conf.d/local-lib.conf
sudo ldconfig
```

Verify no shared libraries are missing (should print nothing):
```bash
ldd "$HOME/.local/bin/MicroXRCEAgent" | grep "not found"
```

### Step 4: Build the ROS 2 Workspace
```bash
source /opt/ros/jazzy/setup.bash
cd ros2_ws
colcon build --packages-select \
  custom_action_interfaces \
  px4_msgs \
  drone_measurements \
  fast_lio \
  drone_frontend \
  slam_backend \
  drone_flight
cd ..
```

### Step 5: Set Up the YOLO Inference Environment (`.venv-yolo`)
```bash
cd mission_planner_handoff
bash handoff/tools/setup.sh
cd ..
```

### Step 6: Download the YOLO Model Weights
```bash
curl -L -o mission_planner_handoff/model_weights/chameleon_best.pt \
  "https://drive.usercontent.google.com/download?id=1nlyUfZxIoIwIZ62qdJ_KCFZi3e-V0jbI&export=download&confirm=t"
```

### Step 7: Install Remaining Python Dependencies (Optional One-Shot Check)
```bash
python3 setup_env.py --verify-all
```

### Step 8: Launch Mission Control
```bash
source /opt/ros/jazzy/setup.bash
python3 mission_server.py --open
```
Open `http://127.0.0.1:8765` in your browser and click **Launch Mission** (or **Advanced settings** to inspect all pre-flight checks).
