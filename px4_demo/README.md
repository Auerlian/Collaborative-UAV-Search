# PX4 waypoint demo

This demo runs PX4 SITL with the PX4 X500 (`gz_x500` airframe), a 3D LiDAR and a fixed room-search camera in
Gazebo world. `start.py` supports one or three PX4 instances. By default it
uses the fixed PX4 test room; `--world PATH` can select another SDF world that
declares `drone_spawn_0` through the requested fleet size. For example, pass
`mission_planner_handoff/current_others/runtime_project/world.sdf` to launch
the current generated world. The launcher derives the Gazebo world name for
PX4 and the camera bridge and places each model at its declared spawn frame.
For three instances it publishes separate camera, point-cloud and PX4 DDS streams.
The Mission Control Combined Mission setup now starts this PX4 fleet with the
multi-drone SLAM stack on the same ROS domain, using the generated SDF's exact
spawn frames. This is a sensor and mapping launch only: it does not assign room
tasks or search. The existing 3D-VFH navigator still controls one drone, and
the regular non-PX4 simulator still starts from the repository's root launcher.

## Prepare Ubuntu

Use Ubuntu 24.04 with ROS 2 Jazzy, Gazebo Harmonic, and the dependencies in the
[SLAM guide](../ros2_ws/SLAM_USAGE.md). Have PyTorch available to the ROS 2
Python interpreter and a PX4-Autopilot checkout with its Gazebo models and
submodules. The checked Lima run used PX4-Autopilot `d6f12ad`. Its versioned
`VehicleStatus` is version 1; this checkout now uses that definition and the
`drone_flight` node subscribes to `/fmu/out/vehicle_status_v1`. Other PX4 topic
schemas still need a broader version compatibility review. The launcher takes
the path to the PX4 checkout.

From the repository root, build the ROS packages in the ROS workspace:

```sh
source /opt/ros/jazzy/setup.bash
cd ros2_ws
colcon build --packages-select drone_measurements drone_frontend slam_backend px4_msgs custom_action_interfaces drone_flight
cd ..
```

Install a compatible Micro XRCE-DDS Agent. The launcher finds it on `PATH` or at
`~/.local/bin/MicroXRCEAgent`; pass `--xrce-agent PATH` to select another
installation. The [vendored source](../ros2_ws/src/Micro-XRCE-DDS-Agent) is
available for a separate CMake build. If an agent is already running, pass
`--no-xrce-agent`.

## Start the demo

In separate terminals, use the same ROS domain. Source ROS and
`ros2_ws/install/setup.bash` in the terminals running ROS nodes or commands.

1. Start the test room and one PX4 instance from the repository root with
   `python3 px4_demo/start.py --px4-dir /path/to/PX4-Autopilot`. This starts the
   PX4 uXRCE-DDS agent on UDP 8888 as well as Gazebo bridges. For the sensor
   fleet smoke check, use `--drones 3`.
2. For one PX4 drone, run `ros2 launch slam_backend slam_stack.launch.py rviz:=true`. Check that
   `/drone1/points` is arriving and the `map` to `drone1/base_link` transform
   and occupied cells are available before issuing a waypoint.
3. Run `ros2 run drone_flight drone_flight`. The
   `/target_setpoint_coordinates` action accepts a goal from the ROS client.
   Choose a reachable point from the live map. Set `GOAL_X`, `GOAL_Y`, and
   `GOAL_Z` to its coordinates in metres in the `map` frame.

```sh
ros2 action send_goal /target_setpoint_coordinates custom_action_interfaces/action/TargetSetpointCoordinates "{x: ${GOAL_X}, y: ${GOAL_Y}, z: ${GOAL_Z}}" --feedback
```

Record the path and action result. A successful run reaches the requested
point and holds there. The action can also return a blocked result. Stop the
nodes and simulator with Ctrl+C when the run is finished.

The three-instance launcher has been smoke-checked for live RGB, camera-info,
3D point clouds and PX4 DDS topics. PX4-Autopilot's base DDS table uses
unsuffixed names, then adds `_v1` for message schemas with version 1, as in
`/fmu/out/vehicle_status_v1` and `/fmu/out/vehicle_local_position_v1`. The camera is now the same fixed
`rgbcam` as the room-search planner's drone (640×480, 1.2 rad FOV, pitched 0.35 rad down, 5 Hz) on
`/drone_N/image` and `/drone_N/camera_info`, optical frame `drone_N/camera_optical_frame`. It replaced PX4's
1280×720, 30 Hz gimbal camera, which nothing used and which made three drones too slow on a machine without a
GPU. Waypoint goals take optional `use_yaw`/`yaw` (turn in place to a heading on arrival) and `direct` (a slow
straight leg without 3D-VFH, for doorway centre lines), e.g.
`{x: 1.0, y: 0.0, z: 1.2, use_yaw: true, yaw: 1.57}`. Live SLAM map construction while PX4 drones
move, generated-world flight and search, coordinated PX4 navigation and the
task-executing Combined Mission path need further integration. The current
Combined Mission setup only launches PX4 and SLAM sensors.

For Gazebo lockstep, `start.py` defaults PX4 `UXRCE_DDS_SYNCT` to `0`. The
external agent-clock synchronizer did not converge in this simulation and
PX4 created no DDS topic writers before convergence. SITL HRT timestamps track
Gazebo `/clock`; set `PX4_PARAM_UXRCE_DDS_SYNCT=1` in the launch environment
only when explicitly testing external clock synchronization.

When `--world` points at a generated SDF, the launcher adds missing Gazebo
Imu, AirPressure, Magnetometer, NavSat and Contact systems, plus a default
GPS origin, to the temporary launched copy. Lima validation confirmed live
PX4 odometry and a SLAM `map → drone1/base_link` transform at the declared
spawn. PX4 preflight still reports strong magnetic interference, so the
vehicle remains disarmed and no waypoint flight has been validated.

For PX4 altitude to replace KISS's drifting z in the SLAM pose output, launch
the single-drone graph with
`px4_local_position_topic:=/fmu/out/vehicle_local_position_v1 require_px4_height:=true`.
For the three-drone graph, use `px4_height_fusion:=true`; it maps PX4 instances
0–2 to the matching drone namespaces and anchors each local NED z at the
declared spawn height. The adapter drops output when a required PX4 height is
invalid or older than 0.5 seconds. This fused path has only been smoke-checked
while disarmed; flight accuracy and generated-world navigation still need
validation. A stationary three-drone Combined run verified status/local-position
messages, fused map-frame poses, and TF chains for all vehicles; see
`mission_planner_handoff/handoff/evidence/combined_px4_clock_sync_off_long_probe.json`.
