# drone_slam_sim: Phase 1 (world, drone, mission)

Simulation package for the collaborative LiDAR SLAM project.
**ROS 2 Jazzy + Gazebo Harmonic, Python only.**

![top view](docs/world_preview.png)

- **World:** three hexagonal rooms on the corners of a 20 m equilateral triangle, connected by
  straight corridors (1.8 m wide, 10.6 m long). Each room has its own set of objects:
  - **room1 (warehouse):** shelves with boxes, crate stack, barrels, pallet, pole
  - **room2 (office):** tables with chairs, cabinet, wall-mounted whiteboard, desk + monitor, pillar
  - **room3 (workshop):** tank, three columns of different heights, stairs, ramp, workbench + pegboard
  - Each corridor has a different pattern of wall pilasters.
- **Drone:** kinematic quadrotor (no tilting) with a 32-channel LiDAR (1024 × 32 points, 10 Hz,
  ±22.5°, 1 cm noise) and a 500 Hz IMU with noise and bias.
- **Mission:** take-off → 360° spin → room1 → room2 → room3 → room1, with a 360° spin at every room
  centre → land.

---

## 1. Install

```bash
# Ubuntu 24.04 + ROS 2 Jazzy already installed
sudo apt install ros-jazzy-ros-gz ros-jazzy-rviz2 ros-jazzy-tf2-ros python3-yaml
```
`ros-jazzy-ros-gz` installs Gazebo Harmonic plus `ros_gz_sim` and `ros_gz_bridge`.

## 2. Build

```bash
mkdir -p ~/slam_ws/src
cp -r drone_slam_sim ~/slam_ws/src/      # this folder
cd ~/slam_ws
colcon build --symlink-install
source install/setup.bash
```

## 3. Run

```bash
ros2 launch drone_slam_sim sim.launch.py
```

| Argument | Default | Meaning |
|---|---|---|
| `drone_name` | `drone1` | Prefix for all topics and frames |
| `route` | `room1,room2,room3,room1` | Room sequence. The drone spawns in the first room |
| `loops` | `1` | Times to fly the route (`0` = forever) |
| `spin_in_rooms` | `true` | 360° spin at take-off and at each room centre |
| `mission` | `true` | `false` = only spawn the drone |
| `gui` | `true` | Gazebo GUI (`false` = headless, faster) |
| `rviz` | `true` | Open RViz with the Phase 1 config |
| `publish_gt_tf` | `true` | TF `world → drone1/base_link` from ground truth (**set `false` from Phase 2 on**) |
| `tum_file` | `''` | Write the ground-truth trajectory to this TUM file, for `evo` |

Example: two loops, recording ground truth and all data for later replay:
```bash
ros2 launch drone_slam_sim sim.launch.py loops:=2 tum_file:=~/slam_runs/run1/gt_drone1.txt
# in another terminal
ros2 bag record -o ~/slam_runs/run1/bag /clock /drone1/points /drone1/imu /drone1/ground_truth/odom /tf_static
```

A full single loop takes about 2.5 minutes of sim time.

## 4. Topics and frames

| Topic | Type | Notes |
|---|---|---|
| `/clock` | `rosgraph_msgs/Clock` | Sim time. Every node uses `use_sim_time: true` |
| `/drone1/points` | `sensor_msgs/PointCloud2` | 10 Hz, `frame_id = drone1/lidar_link`, fields `x y z intensity ring` |
| `/drone1/imu` | `sensor_msgs/Imu` | 500 Hz, `frame_id = drone1/imu_link` |
| `/drone1/cmd_vel` | `geometry_msgs/Twist` | Body-frame velocity + yaw rate (sent by the mission node) |
| `/drone1/ground_truth/odom` | `nav_msgs/Odometry` | **Evaluation only.** True pose in `world` |
| `/drone1/ground_truth/path` | `nav_msgs/Path` | True trajectory, for RViz |

```
world ──(ground truth, Phase 1 only)──> drone1/base_link ──(static)──> drone1/lidar_link  (z = +0.10 m)
                                                          └─(static)──> drone1/imu_link    (identity)
```

## 5. Phase 1 "done" checklist

- [ ] Gazebo shows the three rooms, and the drone takes off from room1
- [ ] RViz shows the LiDAR cloud (coloured by height) lining up with the walls as the drone moves
- [ ] `ros2 topic hz /drone1/points` ≈ 10 Hz and `ros2 topic hz /drone1/imu` ≈ 500 Hz
      (lower if the real-time factor is below 1, which is fine)
- [ ] The mission log prints every waypoint, and the drone lands back in room1
- [ ] `ros2 run tf2_tools view_frames` shows the tree above
- [ ] (optional) a TUM ground-truth file was written

## 6. Things to know before Phase 2 (odometry)

1. **No-return points.** Rays that hit nothing (open ceiling, beyond 40 m) and rays shorter than
   0.5 m come out as `inf`/`-inf` in the cloud. Filter out non-finite points before matching.
2. **No per-point timestamps.** Gazebo captures each scan instantly, so there's no motion
   distortion to correct. Turn deskewing off (KISS-ICP: `deskew: false`, FAST-LIO2: disable
   time-based undistortion).
3. **Kinematic IMU.** The drone never tilts, so the accelerometer sees only the commanded
   accelerations (≤ 0.5 m/s²) plus gravity. The IMU runs at the physics rate (500 Hz), so
   integrating it is consistent. A real drone tilts to accelerate, so expect differences on
   hardware.
4. **TF ownership.** Run Phase 2 with `publish_gt_tf:=false`. Your odometry publishes
   `drone1/odom → drone1/base_link`. To see it next to the ground truth in RViz, publish a static
   `world → drone1/odom` equal to the spawn pose (room1 = origin, yaw 0, z = 0.08).
5. **Never use `/drone1/ground_truth/*` in SLAM code.** Only the mission node and evaluation use it.
6. **Evaluate with evo:** save your odometry as TUM too, then
   `evo_ape tum gt_drone1.txt odom_drone1.txt -a --plot`.

## 7. Changing the world

All dimensions are in `drone_slam_sim/world_geometry.py`, and the furniture is in
`ROOM_OBJECTS` in `drone_slam_sim/world_builder.py`. After editing, regenerate the world and
rebuild:
```bash
cd ~/slam_ws/src/drone_slam_sim
python3 -m drone_slam_sim.world_builder --output worlds/three_rooms.sdf
cd ~/slam_ws && colcon build --symlink-install
```
The mission reads the same geometry module, so waypoints follow automatically.
Keep the line from each room centre to its doors clear, along with a disc of about 1.5 m around
the centre.

## 8. Troubleshooting

| Symptom | Fix |
|---|---|
| No `/drone1/points` messages | The GPU LiDAR needs OpenGL. On VMs/WSL2 try `export LIBGL_ALWAYS_SOFTWARE=1` (slow) or run with a real GPU. Check `gz topic -l \| grep lidar` |
| Drone never spawns | The `create` call runs 3 s after start. On slow machines, raise `spawn_delay` in `sim.launch.py` |
| Drone slowly sinks while hovering | Physics engine ignoring the link's `gravity=false`. Harmless, because the mission controller corrects altitude |
| Drone keeps drifting after you kill the mission | `VelocityControl` keeps applying the last command. Send zero: `ros2 topic pub --once /drone1/cmd_vel geometry_msgs/msg/Twist {}` |
| Real-time factor < 1 | Use `gui:=false`. Sim time keeps everything consistent anyway |

## Package layout

```
drone_slam_sim/
├── drone_slam_sim/
│   ├── world_geometry.py     # single source of truth for the layout
│   ├── world_builder.py      # generates worlds/three_rooms.sdf
│   ├── drone_model.py        # per-drone SDF (LiDAR, IMU, velocity control, ground truth)
│   ├── mission_node.py       # waypoint mission (uses ground truth, not SLAM)
│   └── ground_truth_node.py  # GT path, optional GT TF, TUM export
├── launch/sim.launch.py
├── worlds/three_rooms.sdf    # generated
├── config/phase1.rviz
└── docs/world_preview.png
```
