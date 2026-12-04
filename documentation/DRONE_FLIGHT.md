# Drone Flight Guide

This guide documents the `drone_flight` ROS 2 package: how to launch the simulation and SLAM stack, operate 1 to 3 drones with the 3D-VFH PX4 offboard controller, understand the adaptive speed and Bayesian optimization tuning pipeline, and review the architectural changes made from the original implementation.

---

## Prerequisites & Building

In **every new terminal** before running ROS 2 commands, source ROS 2 Jazzy and the workspace overlay from your repository root (`<REPO_ROOT>`):

```bash
source /opt/ros/jazzy/setup.bash
source <REPO_ROOT>/ros2_ws/install/setup.bash
```

If you edit any files in `drone_flight` or `custom_action_interfaces`, rebuild and re-source the workspace:

```bash
cd <REPO_ROOT>/ros2_ws
colcon build --packages-select custom_action_interfaces drone_flight
source install/setup.bash
```

> **Note:** `drone_flight` runs on pure **NumPy** (no PyTorch dependency is required in the ROS 2 Python environment). The offline tuning scripts in `bayesian_optimization/` additionally use `scikit-optimize` (`skopt`), `torch`, and `matplotlib`.

---

## Required Startup Order (Single Drone)

> **Important:** Start the SLAM stack **before** running `start.py` so TF (`map -> drone1/base_link`) and OctoMap (`/occupied_cells_vis_array`) are ready as soon as Gazebo LiDAR and IMU data begin publishing.

Open separate sourced terminals and launch in this order:

### Terminal 1 — SLAM Stack (start BEFORE `start.py`)

```bash
ros2 launch slam_backend multi_slam_stack.launch.py \
  drones:=drone1 \
  drone1_spawn:=1.5,2.0,0.06,0.0
```

*(If your world SDF defines custom `<frame name="drone_spawn_0">` spawn poses, match `drone1_spawn` to that pose instead.)*

### Terminal 2 — Simulation + PX4 SITL + Micro XRCE-DDS Agent (`start.py`)

```bash
cd <REPO_ROOT>
python3 start.py
```

By default, `start.py`:
- Verifies dependencies via `setup_env.py` (skip with `--skip-setup`).
- **Automatically starts `MicroXRCEAgent udp4 -p 8888`** if UDP port `8888` is not already bound (pass `--no-xrce-agent` if you prefer to run `MicroXRCEAgent udp4 -p 8888` manually in its own terminal).
- Spawns `drone_1` from `drones/drone_1.sdf` (`0.6x` scaled x500 airframe) at `(1.5, 2.0, 0.06)` (or `drone_spawn_0` if defined in the world).
- Runs Gazebo **headless** (`-s`) by default — pass `--enable-gui` to open the Gazebo GUI window.
- Bridges `/clock`, `/drone1/points`, `/drone1/imu`, odometry, and RGB camera topics, and publishes the static `drone1/base_link -> drone1/lidar_link` transform (`z = 0.1080 m` at `DRONE_SCALE = 0.6`).
- Launches PX4 SITL instance `0` with `PX4_UXRCE_DDS_NS=drone1` and configures failsafe/battery/RC parameters (`NAV_DLL_ACT=0`, `COM_LOW_BAT_ACT=0`, `SIM_BAT_MIN_PCT=100.0`, `COM_RCL_EXCEPT=4`).
- **Auto-detects GPU vs. CPU-only mode:** on machines without a usable Gazebo GPU (or when `--cpu-mode` is passed), `start.py` automatically selects software rendering, `0.20x` target RTF, and `--lidar light` (`256x16 @ 5 Hz`, camera `2 Hz`) instead of `1.0x` RTF and `--lidar full` (`512x64 @ 10 Hz`).

Useful `start.py` flags:
- `--drones {1,2,3}` — Number of drones to spawn (default `1`).
- `--enable-gui` — Open the Gazebo GUI.
- `--world <path.sdf>` — Load a custom world SDF (defaults to `world.sdf`, or `px4_demo/test_room.sdf`).
- `--cpu-mode` — Force software rendering, `0.20x` RTF, and `light` LiDAR.
- `--lidar {full,light}` / `--rtf <float>` — Override LiDAR profile or target real-time factor.
- `--no-xrce-agent` — Use an externally started `MicroXRCEAgent`.

### Terminal 3 — Drone Flight Node

```bash
ros2 run drone_flight drone_flight --n-drones 1
```

---

## Scaling to 2 or 3 Drones

The package provides a single unified `DroneFlight(drone_id, n_drones)` implementation in `flight_publisher.py`, with thin entry points `drone_flight` (`drone_id=1`), `drone_flight_2` (`drone_id=2`), and `drone_flight_3` (`drone_id=3`).

Passing `--n-drones <N>` (or positional `<N>`, or `-p n_drones:=<N>`) tells each node how many sister drones are active so it can track their TF poses for inter-drone collision avoidance and apply multi-drone speed scaling.

### 1. Start Multi-Drone SLAM (BEFORE `start.py`)

Match the `drones` list and initial spawn poses to the world. When the world SDF defines no custom `<frame name="drone_spawn_i">` frames, `start.py` spawns drone `i` (`0`-indexed) at `(1.5, 2.0 + 1.5*i, 0.06)`:

**For 2 drones:**
```bash
ros2 launch slam_backend multi_slam_stack.launch.py \
  drones:=drone1,drone2 \
  drone1_spawn:=1.5,2.0,0.06,0.0 \
  drone2_spawn:=1.5,3.5,0.06,0.0
```

**For 3 drones:**
```bash
ros2 launch slam_backend multi_slam_stack.launch.py \
  drones:=drone1,drone2,drone3 \
  drone1_spawn:=1.5,2.0,0.06,0.0 \
  drone2_spawn:=1.5,3.5,0.06,0.0 \
  drone3_spawn:=1.5,5.0,0.06,0.0
```

*(For generated worlds like `seed=602`, use the exact `<frame name="drone_spawn_i">` coordinates from the SDF.)*

### 2. Start Simulation & PX4 SITL

```bash
cd <REPO_ROOT>
python3 start.py --drones 2
# or for 3 drones:
python3 start.py --drones 3
```

### 3. Start One Flight Node per Drone

Open one sourced terminal per drone and pass the total fleet size (`--n-drones 2` or `--n-drones 3`):

```bash
# Drone 1
ros2 run drone_flight drone_flight --n-drones 3

# Drone 2
ros2 run drone_flight drone_flight_2 --n-drones 3

# Drone 3
ros2 run drone_flight drone_flight_3 --n-drones 3
```

### 4. Send Goals to Each Drone

```bash
# Drone 1
ros2 action send_goal /drone1/target_setpoint_coordinates \
  custom_action_interfaces/action/TargetSetpointCoordinates \
  "{x: 0.8, y: 0.2, z: 1.5}" --feedback

# Drone 2
ros2 action send_goal /drone2/target_setpoint_coordinates \
  custom_action_interfaces/action/TargetSetpointCoordinates \
  "{x: 0.8, y: 1.2, z: 1.5}" --feedback

# Drone 3
ros2 action send_goal /drone3/target_setpoint_coordinates \
  custom_action_interfaces/action/TargetSetpointCoordinates \
  "{x: 0.8, y: 2.7, z: 1.5}" --feedback
```

---

## Action Interface & Flight Lifecycle

Each flight node exposes a ROS 2 Action Server of type `custom_action_interfaces/action/TargetSetpointCoordinates` on `/drone<N>/target_setpoint_coordinates`.

### Action Fields

| Section | Field | Type | Default | Description |
| :--- | :--- | :--- | :--- | :--- |
| **Goal** | `x`, `y`, `z` | `float32` | — | Target coordinates in meters in the `map` frame (ENU). |
| **Goal** | `yaw` | `float32` | `0.0` | Post-arrival heading command. When `use_yaw: false`, relative clockwise rotation in **degrees** (`0–360`). When `use_yaw: true`, absolute ENU target yaw in **radians**. |
| **Goal** | `use_yaw` | `bool` | `false` | Switches `yaw` between relative degrees (`false`) and absolute ENU radians (`true`). |
| **Goal** | `direct` | `bool` | `false` | *Legacy field kept for interface compatibility (unused by `flight_publisher.py`).* |
| **Goal** | `max_speed` | `float32` | `0.0` | *Legacy field kept for interface compatibility (unused by `flight_publisher.py`).* |
| **Feedback** | `current_x`, `current_y`, `current_z` | `float32` | — | Live drone position in `map` frame (ENU). |
| **Result** | `result` | `string` | — | Human-readable outcome (`"Goal reached successfully."`, cancel/abort reason). |

**Examples with yaw:**

```bash
# Fly to (2.0, 1.5, 1.5) then perform a 90° clockwise scan turn
ros2 action send_goal /drone1/target_setpoint_coordinates \
  custom_action_interfaces/action/TargetSetpointCoordinates \
  "{x: 2.0, y: 1.5, z: 1.5, yaw: 90.0, use_yaw: false}" --feedback

# Fly to (2.0, 1.5, 1.5) then align to absolute ENU yaw = 1.5708 rad (+Y)
ros2 action send_goal /drone1/target_setpoint_coordinates \
  custom_action_interfaces/action/TargetSetpointCoordinates \
  "{x: 2.0, y: 1.5, z: 1.5, yaw: 1.5708, use_yaw: true}" --feedback
```

### What Happens During a Goal

1. **20 Hz Offboard Heartbeat & Active Hold:** A dedicated timer (`offboard_heartbeat_timer_callback`) streams `/drone<N>/fmu/in/offboard_control_mode` (velocity mode) and `/drone<N>/fmu/in/trajectory_setpoint` at 20 Hz. When hovering (`speed == 0.0` with `hold_xyz` set), it runs a closed-loop proportional ENU position-hold controller (`±0.20 m/s` XY, `±0.25 m/s` Z) so the drone does not drift between legs.
2. **Phase 1 — Arm, Offboard, & Takeoff (30 Hz):**
   - If the drone is already airborne (`initial_z >= 0.5 m`) and in `OFFBOARD` mode, Phase 1 is skipped immediately.
   - Otherwise, it sends `VEHICLE_CMD_DO_SET_MODE` (Offboard) and `VEHICLE_CMD_COMPONENT_ARM_DISARM` (Arm) and climbs at `1.0 m/s` until reaching `min(initial_z + 1.35, max(0.85, target_z - 0.05))`.
   - Aborts if takeoff exceeds `120 s` or if PX4 reports a flip (`|roll|` or `|pitch| > 55°`).
3. **Phase 2 — Multi-Radius 3D-VFH Navigation (30 Hz):**
   - Reads pose from TF (`map -> drone<N>/base_link`), sister-drone poses from TF, and occupied voxels from `/occupied_cells_vis_array`.
   - Computes a collision-free body-frame unit vector `v_best` and adaptive speed, transforms ENU body velocity to PX4 NED velocity, and streams setpoints until `|dx|, |dy|, |dz| < 0.15 m`.
   - Aborts if blocked for `> 60` consecutive cycles (~2 s at 30 Hz) or if navigation exceeds `140 s`.
4. **Post-Arrival Yaw Rotation:**
   - If a turn is requested, smoothly ramps the NED yaw setpoint at **`20 deg/s`** while actively holding `(target_x, target_y, target_z)`. The slow rate preserves FAST-LIO2 LiDAR-inertial tracking during in-place rotations.
5. **Cancellation & Safety Monitoring:**
   - Goal cancellation (`cancel_callback`) immediately halts the drone and engages active position hold (`halt()`).
   - During flight and turns, the node monitors `/drone<N>/fmu/out/vehicle_odometry` and `/drone<N>/fmu/out/sensor_combined`, aborting immediately on:
     - **Flip:** `|roll| > 55°` or `|pitch| > 55°`
     - **Ground hit:** PX4 altitude `< 0.25 m`
     - **IMU impact:** lateral accel `> 10 m/s²`, total accel `> 30 m/s²`, `az > 3 m/s²`, or gyro rate `> 10 rad/s`
     - **Offboard loss:** out of `OFFBOARD` mode for `> 25` consecutive ticks

---

## 3D-VFH Navigation & Adaptive Speed Control

### Multi-Radius 3D-VFH Obstacle Avoidance

Instead of a single fixed lookahead sphere, `flight_publisher.py` evaluates a descending list of search radii:

```python
r_floor = 0.55 if DRONE_SCALE <= 0.65 else 0.8
self.radius = [5.0, 4.0, 3.0, 2.0, 1.5, 1.0, r_floor]
```

On each 30 Hz cycle:
1. **OctoMap Caching & Local Extraction:** Occupied voxels from `/occupied_cells_vis_array` (`ns == 'map'`) are cached per message, filtered to ignore self-hits (`d_N <= 0.30 * DRONE_SCALE`), and clipped to `valid_radii[0]` (only radii `<= d_goal + 0.3 m`, or `[r_floor]`). Overhead obstacles (such as hanging lamps) whose inflated angular cone overlaps `+45°` are retained.
2. **Spherical Polar Histogram (`120 × 30`):** Azimuth (`360°`) and elevation (`[-45°, +45°]`) are binned at `3°` resolution using vectorized NumPy operations. Each obstacle inflates by `rsn = max(voxel_half_size, octomap_node_radius) + drone_radius`, where `drone_radius = 0.3845 * sqrt(3) / 2 ≈ 0.333 m` at `DRONE_SCALE = 0.6`.
3. **Sister-Drone Projection:** Any sister drone within `max(radius, 1.0)` is projected directly into the histogram as blocked cells with inflation radius `rsn_drone = 2 * drone_radius`.
4. **Candidate Selection:** A `2 × 2` sliding window finds all completely free angular windows (`bins == 0`) and minimizes:
   $$\text{score} = 5.0 \cdot \delta_{\text{goal}} + 4.5 \cdot \delta_{\text{prev}}$$
   where $\delta_{\text{goal}}$ is the angle to the target and $\delta_{\text{prev}}$ is the angle to the previous heading (for smoothness).
5. **Radius Fallback:** The controller iterates from largest to smallest radius and accepts the first radius that yields a forward-progress direction ($\delta_{\text{goal}} < 85^\circ$). If only wider-angle detours exist, it falls back to the best available direction capped at `0.25 m/s`. This lets the drone fly fast in open rooms using large radii (`3–5 m`) while automatically tightening down to `0.55 m` to squeeze cleanly through doorways and tight corridors.

### Adaptive Speed Equation

Once `v_best` and the active `radius` are chosen, the flight speed is modulated smoothly between `v_min = 0.25 m/s` and `v_max`:

$$v = v_{\min} + (v_{\max} - v_{\min}) \cdot \alpha_r \cdot \alpha_d \cdot \alpha_\delta \cdot \alpha_{n_{\text{drone}}} \cdot \alpha_{d_{\text{drone}}}$$

where each factor lies in $[0, 1]$:

| Factor | Formula | Physical Role |
| :--- | :--- | :--- |
| $\alpha_r$ | $1 - e^{-k_r \max(0,\, r - r_{\min})}$ | Slows down when the active VFH search radius $r$ shrinks near walls, furniture, or doorways. |
| $\alpha_d$ | $1 - e^{-k_d \max(0,\, d_{\text{goal}})}$ | Decelerates smoothly as distance to the goal $d_{\text{goal}}$ approaches zero, preventing overshoot. |
| $\alpha_\delta$ | $\cos\!\left(\min(|\delta_{\text{goal}}|,\, \frac{\pi}{2})\right)^{k_\delta}$ | Slows down sharply when steering away from the goal line (e.g., sharp cornering or obstacle detours). |
| $\alpha_{n_{\text{drone}}}$ | $e^{-k_{n\text{drone}} \max(0,\, n_{\text{drones}} - 1)}$ | Applies a global conservatism factor when operating in a 2- or 3-drone fleet. |
| $\alpha_{d_{\text{drone}}}$ | $1 - e^{-k_{d\text{drone}} \max(0,\, d_{\text{closest}})}$ (or $1.0$ for 1 drone) | Slows down proportionally when a sister drone is nearby. |

---

## Bayesian Optimization & Flight Validation (`bayesian_optimization/`)

Hand-tuning the 6 coupled parameters `(v_max, kr, kd, kdelta, kndrone, kddrone)` across 1-, 2-, and 3-drone indoor missions is slow and brittle. The `ros2_ws/src/drone_flight/bayesian_optimization/` directory implements a full **Gaussian-Process Bayesian Optimization (BO)** and **flight visualization** pipeline to tune and verify these parameters end-to-end in Gazebo + PX4 SITL + FAST-LIO2 SLAM.

### Search Space

| Parameter | Lower Bound | Upper Bound | Production Value (Trial #23) |
| :--- | :---: | :---: | :---: |
| `v_max` | `1.2` | `2.5` | **`1.8082`** |
| `kr` | `0.6` | `3.5` | **`1.4270`** |
| `kd` | `0.6` | `2.5` | **`1.1784`** |
| `kdelta` | `3.8` | `6.2` | **`4.4456`** |
| `kndrone` | `0.0` | `0.5` | **`0.1140`** |
| `kddrone` | `0.5` | `4.0` | **`1.5262`** |

### Multi-Stage Objective & Penalty Function

Each BO trial evaluates a candidate parameter vector sequentially across **three full simulation stages** (`1-drone`, `2-drone`, and `3-drone`), restarting SLAM, Gazebo, PX4 SITL, and the XRCE-DDS agent cleanly between stages (with up to 3 boot retries that do not penalize transient startup failures; a stage that fails to boot 3 times receives `+15000.0`).

For each waypoint leg flown by each drone, the per-leg cost is:

$$J_{\text{leg}} = T_{\text{elapsed}} + 2.0 \cdot P_{\text{clearance}} + P_{\text{fail}}$$

- **$T_{\text{elapsed}}$:** Sim-time duration of the leg in seconds (rewards fast convergence).
- **$P_{\text{clearance}}$:** Accumulated at 30 Hz whenever the closest obstacle distance $d_{\min}$ drops below $d_{\text{safe}} = 0.48\text{ m}$ (for `DRONE_SCALE <= 0.65`, else `0.75 m`):
  $$P_{\text{clearance}} = \sum_{d_{\min} < d_{\text{safe}}} (d_{\text{safe}} - d_{\min})^2 \cdot \frac{1}{30}$$
- **$P_{\text{fail}}$:** `0.0` on success; **`500.0`** on any crash (flip, IMU impact, ground hit, OFFBOARD loss), block (`> 60` ticks), or timeout — plus `500.0` for every remaining unexecuted leg in that drone's route.

The trial's total penalty is the sum of all active drones' penalties across all three stages (`1d + 2d + 3d`).

### Benchmark Progression: Speed Test 1 (`seed=7`) → Speed Test 2 (`seed=602`)

1. **Speed Test 1 (`flight_speed_test.py`, `world_seed=7`, 23 trials):**
   - Initial 1/2/3-drone optimization run logged in `bo_logs/bo_shared_20261129_020714.jsonl` and summarized in `bo_logs/test1_best_params.json`.
   - Produced two zero-crash winners (`Trial #4`, penalty `593.30`; `Trial #26`, penalty `599.11`) plus two diverse strong candidates (`Trial #11` and `Trial #10`).
2. **Speed Test 2 (`flight_speed_test_2.py`, `world_seed=602`, 29 trials):**
   - Built on a reproducible, harder multi-room indoor map (`seed=602`, generated identically across machines via `generate_map.py`) featuring multi-room routes, doorway mutexes, shared corridors (`R3`, `R8`), a large room (`R2`), and yaw scans.
   - Warm-started with the 4 top/diverse parameter sets from Speed Test 1, followed by 25 GP-guided BO epochs (`bo_logs/bo_shared_test2_20261129_051333.jsonl`, summarized in `bo_logs/test2_best_params.json`).

**Winning Production Parameters (Speed Test 2, Trial #23 — Zero Crashes Across All Stages):**

| Metric | Value |
| :--- | :--- |
| **Total Penalty** | **`824.62`** (Runner-up Trial #19: `2810.88`; Rank 3 Trial #24: `4795.19`) |
| **1-Drone Stage Penalty** | `241.2` |
| **2-Drone Stage Penalty** | `266.6` |
| **3-Drone Stage Penalty** | `316.8` |
| **Zero Crashes (1d / 2d / 3d)** | Yes |
| **Parameters** | `v_max=1.8082`, `kr=1.4270`, `kd=1.1784`, `kdelta=4.4456`, `kndrone=0.1140`, `kddrone=1.5262` |

These exact constants are baked into `flight_publisher.py` as `BEST_V_MAX`, `BEST_KR`, `BEST_KD`, `BEST_KDELTA`, `BEST_KNDRONE`, and `BEST_KDDRONE`.

### Distributed Multi-Laptop / Colab Parallelization

Because each 1d/2d/3d simulation trial takes several minutes, `bo_coordinator.py` implements an **asynchronous HTTP JSON coordinator** so multiple laptops (or Colab workers via `colab_worker.ipynb` / `colab_setup.sh`) can evaluate trials in parallel:

- **Surrogate & Acquisition:** Uses `skopt.Optimizer` with a Gaussian Process (`base_estimator="GP"`) and `gp_hedge` acquisition function.
- **Asynchronous Parallelism (Kriging Believer):** While other workers have trials in flight, the coordinator predicts their expected penalties $\hat{y}$ using the current GP model and temporarily tells the optimizer `(x_inflight, y_hat)` before proposing the next candidate — preventing multiple workers from duplicating the same point in parameter space.
- **Fault Tolerance:** Leases expire automatically (`--lease-timeout`, default `2700 s`) if a worker disconnects, and previous `.jsonl` runs can be loaded with `--warm-start`.

**Running a distributed BO campaign:**

```bash
# 1. Generate the reproducible Speed Test 2 map (seed=602) into world.sdf
cd <REPO_ROOT>/ros2_ws/src/drone_flight/bayesian_optimization
python3 generate_map.py --seed 602

# 2. Start the coordinator on the host machine (default port 8765)
python3 bo_coordinator.py --epochs 29

# 3. (Optional, Windows WSL host) Forward port 8765 to LAN for other laptops
# Run expose_bo_port.ps1 in an elevated PowerShell window

# 4. Connect workers on each machine (after sourcing ROS 2 + workspace)
python3 flight_speed_test_2.py --no-gui --worker http://127.0.0.1:8765
# On another laptop on the same network:
python3 flight_speed_test_2.py --no-gui --worker http://<HOST_IP>:8765

# 5. Monitor live progress and best trial
python3 bo_monitor.py --url http://127.0.0.1:8765
```

### Flight Recording & 4-Up Visualization Dashboard

To visually audit and verify winning parameters on the `seed=602` 3-drone mission:

- **`record_flight_visualization.py`**: Runs the full 3-drone Speed Test 2 mission with synchronized simulation-time multi-camera recording (3 onboard FPV cameras, wide-angle room/corridor cameras, top-down bird's-eye overview, Smart Director cut, and per-drone room-follow views) and generates a mission report (`report.json`, `report.md`, `report.html`) detailing flight times, doorway crossings, 1/2/3-drone co-occupancy, inter-drone & obstacle near-hits, and SLAM vs. ground-truth RMSE.
- **`visualize_flight_dashboard.py`**: Serves a local web dashboard with synchronized 1-up / 2-up / 3-up / 2×2 4-up video playback, HTTP 206 timeline scrubbing, click-to-seek report events, and an interactive SVG floorplan.

```bash
cd <REPO_ROOT>/ros2_ws/src/drone_flight/bayesian_optimization

# Record a full 3-drone visualization run and launch the dashboard when finished
python3 record_flight_visualization.py --serve

# Or serve an existing recorded run
python3 visualize_flight_dashboard.py --run viz_runs/<run_dir> --port 8088
```

---

## How Multi-Drone Integration Works in `start.py`

1. **Scaled Per-Drone SDFs (`drones/`):** `make_world()` loads `drones/drone_1.sdf`, `drones/drone_2.sdf`, and `drones/drone_3.sdf` (`0.6x` scaled x500 airframes). Each SDF defines its own `<model name="drone_N">`, `<gz_frame_id>droneN/lidar_link</gz_frame_id>`, LiDAR scan, odometry, and fixed RGB camera topics.
2. **Per-Drone PX4 SITL Instances:** For each `offset` in `0..N-1`, `start.py` launches `px4 -i <offset>` with:
   - `PX4_GZ_MODEL_NAME=drone_<offset+1>`
   - `PX4_UXRCE_DDS_NS=drone<offset+1>` *(no leading `/` — PX4 prepends `/` automatically)*
   - `MAV_SYS_ID = offset + 1` (`1`, `2`, `3`), matching `msg.target_system = self.drone_id` in `DroneFlight`.
3. **Dynamic `px4_msgs` Versioning:** `flight_publisher.py` reads `VehicleStatus.MESSAGE_VERSION` and `VehicleCommand.MESSAGE_VERSION` at runtime and automatically appends `_v<N>` to `/drone<N>/fmu/out/vehicle_status` and `/drone<N>/fmu/in/vehicle_command`, avoiding topic mismatches across PX4 updates.
4. **Bridges & Static TFs:** `start.py` automatically bridges `/drone<N>/points`, `/drone<N>/imu`, `/evaluation/drone_<N>/ground_truth`, and RGB camera topics, and publishes `drone<N>/base_link -> drone<N>/lidar_link` at `z = 0.1080 m` (`0.18 * DRONE_SCALE`).

---

## Troubleshooting

- **Double-slash topics like `//drone1/fmu/...`:** Ensure `PX4_UXRCE_DDS_NS` is `drone1` (without a leading `/`).
- **Drone does not arm or take off:** Verify `MicroXRCEAgent` is running (either via `start.py` or manually on UDP `8888`), check `ros2 topic list | grep fmu` shows `/drone1/fmu/...`, and confirm `px4_msgs` was rebuilt after any PX4 update.
- **`Could not transform map to drone1/base_link`:** Ensure `multi_slam_stack.launch.py` was started **before** `start.py` and confirm both `ros2 topic hz /drone1/points` and `ros2 topic hz /drone1/imu` are active.
- **Slow simulation or sluggish flight on CPU-only laptops:** Run `python3 start.py --cpu-mode` (or let `start.py` auto-detect CPU mode) so Gazebo uses `0.20x` RTF and the `light` LiDAR profile.
- **Drone drifts slightly or misaligns with OctoMap at spawn:** Make sure `drone<N>_spawn` passed to `multi_slam_stack.launch.py` matches the exact spawn poses in `world.sdf` (or `start.py`'s default `1.5, 2.0 + 1.5*i, 0.06`).

---

## Evolution of Drone Flight: What Changed & Why

The current `drone_flight` stack evolved substantially from the original single-drone 3D-VFH prototype documented in the earlier guide:

1. **Airframe Downscaling (`DRONE_SCALE = 0.6`):**
   - *Old:* Full-size x500 airframes (`DRONE_SCALE = 1.0`).
   - *New:* `0.6x` scaled x500 models with scaled collision radius (`~0.333 m`), self-hit filter, and `lidar_link` offset (`0.108 m`).
   - *Why:* The full-size drone was physically too large to reliably pass through indoor doorways without clipping frames.
2. **Fixed Radius → Multi-Radius 3D-VFH (`[5.0, 4.0, 3.0, 2.0, 1.5, 1.0, 0.55]` m):**
   - *Old:* Single fixed lookahead radius (`r_max = 2.0 m`).
   - *New:* Multi-radius search with OctoMap caching, overhead-obstacle cone overlap handling, and `85°` forward-progress selection with fallback.
   - *Why:* A single fixed radius was too stiff to navigate tight rooms and doorways — large radii blocked valid narrow passages, while small radii couldn't plan smooth paths in open rooms.
3. **Rigid Speed → Bayesian-Optimized Adaptive Speed Law:**
   - *Old:* Stiff speed scaling with hand-picked constants.
   - *New:* 5-factor adaptive speed equation (`α_r · α_d · α_δ · α_ndrone · α_ddrone`) tuned via distributed Gaussian-Process Bayesian Optimization across 1-, 2-, and 3-drone missions (`seed=7` → `seed=602`, Trial #23 zero-crash winner).
   - *Why:* The old speed profile was too stiff, causing both collisions in tight spaces/multi-drone encounters and very slow convergence toward waypoints.
4. **30 Hz Control Loop & Pure NumPy Migration:**
   - *Old:* 10 Hz loop using PyTorch tensors and 3 duplicated node files (`flight_publisher.py`, `flight_publisher_2.py`, `flight_publisher_3.py`).
   - *New:* 30 Hz loop with `ReentrantCallbackGroup`, vectorized NumPy, and one unified `DroneFlight(drone_id, n_drones)` class with 9-line wrappers for drones 2 and 3.
   - *Why:* Removes the heavy PyTorch dependency from ROS Python, increases obstacle-avoidance responsiveness, enables non-blocking goal cancellation, and eliminates code duplication across drones.
5. **Multi-Drone Awareness & FAST-LIO2 SLAM Integration:**
   - *Old:* No inter-drone avoidance; earlier KISS-ICP odometry; static `vehicle_command_v1` topic.
   - *New:* Sister-drone TF projection into the VFH histogram, `--n-drones` fleet awareness, FAST-LIO2 + GTSAM SLAM (bridging `/drone<N>/imu`), and dynamic `px4_msgs` `_v<N>` topic suffixing.
   - *Why:* Prevents mid-air drone-to-drone collisions, improves indoor odometry/mapping accuracy, and keeps ROS–PX4 topics compatible across `px4_msgs` versions.
6. **Yaw Scanning, Active Position Hold, Cancellation, & Crash Detection:**
   - *Old:* Open-loop zero-velocity hover on completion; no yaw control, cancel handling, or crash monitoring.
   - *New:* Post-arrival yaw rotation at `20 deg/s` (`yaw` + `use_yaw`), closed-loop ENU position hold (`hold_xyz`) inside the 20 Hz heartbeat timer, `cancel_callback`, and real-time PX4 odometry/IMU crash, flip, ground-hit, OFFBOARD-loss, and timeout guards.
   - *Why:* Enables reliable camera scanning without breaking SLAM tracking, prevents hover drift between legs, and allows safe mission preemption and automated crash detection during BO runs.
7. **Automated `start.py` & Portable CPU/GPU Support:**
   - *Old:* Required launching `MicroXRCEAgent` manually in a separate terminal and assumed GPU-capable Gazebo settings.
   - *New:* `start.py` auto-manages `MicroXRCEAgent`, runs Gazebo headless by default, configures PX4 failsafe/battery params, and auto-detects CPU-only machines (`0.20x` RTF + `light` LiDAR).
   - *Why:* Simplifies launch workflow and makes the stack usable across both GPU workstations and CPU-only laptops.
