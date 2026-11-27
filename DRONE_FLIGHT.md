# Drone Flight Guide

This guide explains how to launch the simulation stack, run the `drone_flight` ROS 2 action server node(s), send target waypoint goals, and scale the setup from 1 drone up to 3 drones.

---

## Prerequisites & Sourcing

In **every new terminal** before running ROS 2 commands, source both ROS 2 Jazzy and the workspace overlay:

```bash
source /opt/ros/jazzy/setup.bash
source ~/IntelRobotics_project/Collaborative-UAV-Search/ros2_ws/install/setup.bash
```

If you have edited any files in `drone_flight` or `custom_action_interfaces`, rebuild the workspace first:

```bash
cd ~/IntelRobotics_project/Collaborative-UAV-Search/ros2_ws
colcon build --packages-select custom_action_interfaces drone_flight
source install/setup.bash
```

---

## Required Startup Order (Single Drone)

> **Important:** Start the SLAM stack **before** running `start.py` so TF (`map -> drone1/base_link`) and OctoMap (`/occupied_cells_vis_array`) are ready as soon as simulation LiDAR data begins publishing.

Open separate terminals (each sourced as shown above) and launch in this order:

### Terminal 1 — SLAM Stack (start BEFORE `start.py`)

For 1 drone:
```bash
ros2 launch slam_backend multi_slam_stack.launch.py \
  drones:=drone1 \
  drone1_spawn:=1.5,2.0,0.06,0.0
```
*(Or for the single-drone launch file: `ros2 launch slam_backend slam_stack.launch.py`.)*

### Terminal 2 — Micro XRCE-DDS Agent (PX4 ↔ ROS 2 bridge)

```bash
MicroXRCEAgent udp4 -p 8888
```

### Terminal 3 — Simulation + PX4 SITL (`start.py`)

```bash
cd ~/IntelRobotics_project/Collaborative-UAV-Search
python3 start.py
```

By default, `start.py` spawns **`drone_1`** from `drones/drone_1.sdf` at `(1.5, 2.0, 0.06)`, starts `ros_gz_bridge`, publishes the static `drone1/base_link -> drone1/lidar_link` transform, and launches PX4 SITL instance `0` with `PX4_UXRCE_DDS_NS=drone1`.

### Terminal 4 — Drone Flight Node

```bash
ros2 run drone_flight drone_flight
```

---

## Sending Goals to the Drone Flight Node

Each flight node exposes a ROS 2 Action Server of type `custom_action_interfaces/action/TargetSetpointCoordinates` under `/drone<N>/target_setpoint_coordinates`.

### Sample Command (Drone 1)

```bash
ros2 action send_goal /drone1/target_setpoint_coordinates \
  custom_action_interfaces/action/TargetSetpointCoordinates \
  "{x: 0.8, y: 0.2, z: 2.0}" --feedback
```

### What Happens When You Send a Goal

1. **Goal fields (`x`, `y`, `z`):** Target coordinates in meters in the `map` frame (ENU).
2. **Phase 1 — Arm & Takeoff:** The node streams a 20 Hz PX4 offboard heartbeat (`/drone1/fmu/in/offboard_control_mode`) and trajectory setpoints (`/drone1/fmu/in/trajectory_setpoint`), switches PX4 into Offboard mode, arms the vehicle via `/drone1/fmu/in/vehicle_command_v1`, and climbs to the safe takeoff altitude (`1.5 m`).
3. **Phase 2 — 3D-VFH Navigation:** At 10 Hz, the node reads the drone's pose from TF (`map -> drone1/base_link`) and obstacles from `/occupied_cells_vis_array`, computes a collision-free velocity vector using 3D-VFH, converts ENU body velocity to PX4 NED velocity, and publishes setpoints until the drone is within `0.1 m` of `(x, y, z)`.
4. **Feedback (`--feedback`):** Streams `current_x`, `current_y`, and `current_z` continuously while flying.
5. **Completion / Abort:**
   - **Succeeded:** Drone hovers at zero velocity (`"Goal reached successfully."`).
   - **Aborted:** If no safe direction is found for > 30 consecutive cycles (~3 s), the drone hovers and aborts (`"Goal aborted due to being blocked."`).

---

## Running More Than 1 Drone (2 or 3 Drones)

The repository already includes per-drone SDF models (`drones/drone_1.sdf`, `drones/drone_2.sdf`, `drones/drone_3.sdf`) and three flight publisher executables (`drone_flight`, `drone_flight_2`, `drone_flight_3`).

### 1. Start Multi-Drone SLAM (BEFORE `start.py`)

Match the `drones` list and initial spawn poses to the number of drones you are launching (`start.py` spawns drones at `x=1.5, y=2.0 + 1.5*i, z=0.06` when the world defines no custom spawn frames):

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

### 2. Start Micro XRCE-DDS Agent

A single agent handles all PX4 instances on UDP port `8888` (each PX4 instance automatically gets a unique `UXRCE_DDS_KEY` and `MAV_SYS_ID` from `-i <instance>`):

```bash
MicroXRCEAgent udp4 -p 8888
```

### 3. Start `start.py` with `--drones 2` or `--drones 3`

```bash
cd ~/IntelRobotics_project/Collaborative-UAV-Search
python3 start.py --drones 2
# or for 3 drones:
python3 start.py --drones 3
```

### 4. Start One Flight Publisher Node per Drone

Open one sourced terminal per drone:

```bash
# Drone 1
ros2 run drone_flight drone_flight

# Drone 2
ros2 run drone_flight drone_flight_2

# Drone 3 (when using --drones 3)
ros2 run drone_flight drone_flight_3
```

### 5. Send Goals to Each Drone

```bash
# Drone 1
ros2 action send_goal /drone1/target_setpoint_coordinates \
  custom_action_interfaces/action/TargetSetpointCoordinates \
  "{x: 0.8, y: 0.2, z: 2.0}" --feedback

# Drone 2
ros2 action send_goal /drone2/target_setpoint_coordinates \
  custom_action_interfaces/action/TargetSetpointCoordinates \
  "{x: 0.8, y: 1.2, z: 2.0}" --feedback

# Drone 3
ros2 action send_goal /drone3/target_setpoint_coordinates \
  custom_action_interfaces/action/TargetSetpointCoordinates \
  "{x: 0.8, y: 2.7, z: 2.0}" --feedback
```

---

## How Multi-Drone Works in `start.py` (Up to 3 Drones)

`start.py` already supports 1, 2, or 3 drones via `--drones {1,2,3}` (default is `1`). If you want to change the default drone count permanently or customize spawn poses/models:

1. **Default drone count:** In `start.py`, update `default=1` on:
   ```python
   parser.add_argument('--drones', type=int, choices=(1, 2, 3), default=1)
   ```
2. **Per-drone SDF files (`drones/`):** `make_world()` automatically loads `drones/drone_1.sdf`, `drones/drone_2.sdf`, and `drones/drone_3.sdf` when present. Each SDF defines its own:
   - `<model name="drone_N">`
   - `<gz_frame_id>droneN/lidar_link</gz_frame_id>`
   - `<topic>/drone_N/scan</topic>`
   - `<odom_topic>/drone_N/odom</odom_topic>`
   - `<robot_base_frame>drone_N</robot_base_frame>`
3. **Per-drone PX4 SITL instances:** For each `offset` in `0..N-1`, `start.py` launches `PX4-Autopilot/build/px4_sitl_default/bin/px4 -i <offset> -d` with:
   - `PX4_GZ_MODEL_NAME=drone_<offset+1>`
   - `PX4_UXRCE_DDS_NS=drone<offset+1>` *(no leading `/` — PX4 prepends `/` automatically)*
   - Automatic `MAV_SYS_ID = offset + 1` (`1`, `2`, `3`) matching `msg.target_system` in `flight_publisher.py`, `flight_publisher_2.py`, and `flight_publisher_3.py`.
4. **Per-drone ROS–Gazebo bridges & static TFs:** `bridge_topics()` and the `static_transform_publisher` loop automatically bridge `/drone<N>/points`, odometry, camera, and `drone<N>/base_link -> drone<N>/lidar_link` for every spawned drone.

---

## Quick Troubleshooting

- **Double-slash topics like `//drone1/fmu/...`:** Make sure `PX4_UXRCE_DDS_NS` is set to `drone1` (without a leading `/`).
- **Drone does not arm or take off:** Verify `MicroXRCEAgent udp4 -p 8888` is running, check `ros2 topic list | grep fmu` shows `/drone1/fmu/...`, and confirm `msg.target_system` matches the PX4 instance (`1` for drone 1, `2` for drone 2, `3` for drone 3).
- **`Could not transform map to drone1/base_link`:** Confirm SLAM was started before `start.py` and that `ros2 topic hz /drone1/points` is active.
