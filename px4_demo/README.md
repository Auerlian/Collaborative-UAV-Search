# PX4 waypoint demo

This demo runs Abdal's 3D-VFH navigator with one simulated PX4 drone in its own
Gazebo test room. It uses Ahmad's SLAM pose and OctoMap output to navigate to a
supplied point. The regular simulator still starts from the repository's root
launcher.

## Prepare Ubuntu

Use Ubuntu 24.04 with ROS 2 Jazzy, Gazebo Harmonic, and the dependencies in the
[SLAM guide](../ros2_ws/SLAM_USAGE.md). Have PyTorch available to the ROS 2
Python interpreter and a PX4-Autopilot checkout with its Gazebo models and
submodules. Use the PX4 revision that matches this workspace's vendored
`px4_msgs`, including the versioned vehicle status and command topics. The
launcher takes the path to that checkout.

From the repository root, build the ROS packages in the ROS workspace:

```sh
source /opt/ros/jazzy/setup.bash
cd ros2_ws
colcon build --packages-select drone_measurements drone_frontend slam_backend px4_msgs custom_action_interfaces drone_flight
cd ..
```

Install a compatible Micro XRCE-DDS Agent. The [vendored source](../ros2_ws/src/Micro-XRCE-DDS-Agent)
is available for a separate CMake build.

## Start the demo

In separate terminals, use the same ROS domain. Source ROS and
`ros2_ws/install/setup.bash` in the terminals running ROS nodes or commands.

1. Start the PX4 bridge with `MicroXRCEAgent udp4 -p 8888`.
2. Start the test room and PX4 from the repository root with
   `python3 px4_demo/start.py --px4-dir /path/to/PX4-Autopilot`.
3. Run `ros2 launch slam_backend slam_stack.launch.py rviz:=true`. Check that
   `/drone1/points` is arriving and the `map` to `drone1/base_link` transform
   and occupied cells are available before issuing a waypoint.
4. Run `ros2 run drone_flight drone_flight`. The
   `/target_setpoint_coordinates` action accepts a goal from the ROS client.
   Choose a reachable point from the live map. Set `GOAL_X`, `GOAL_Y`, and
   `GOAL_Z` to its coordinates in metres in the `map` frame.

```sh
ros2 action send_goal /target_setpoint_coordinates custom_action_interfaces/action/TargetSetpointCoordinates "{x: ${GOAL_X}, y: ${GOAL_Y}, z: ${GOAL_Z}}" --feedback
```

Record the path and action result. A successful run reaches the requested
point and holds there. The action can also return a blocked result. Stop the
nodes and simulator with Ctrl+C when the run is finished.

This launch path covers the supplied test room and one PX4 instance. Running on
generated worlds or coordinating several PX4 drones needs further integration.
