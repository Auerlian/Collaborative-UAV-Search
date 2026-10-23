# Robotics team starter

A shared Gazebo room and a basic drone for individual development. No search,
SLAM, mission controller, dashboard or experiment results are included.

## Setup

Use Ubuntu 24.04 with ROS 2 Jazzy already installed. Install the Gazebo integration:

```bash
sudo apt install ros-jazzy-ros-gz
source /opt/ros/jazzy/setup.bash
```

Run these commands from this folder. There is no colcon build or pip dependency list.

Terminal 1:

```bash
python3 start.py
```

Terminal 2, with ROS sourced too:

```bash
python3 test_drone.py
```

The test uses simulator truth to take off to 1 m, hover for five seconds and land.
It tests basic vertical flight only, not navigation, localisation or obstacle avoidance.
Wait for its PASS message. Ctrl+C in terminal 1 closes the simulator and bridge.

For three separate drones, start with `python3 start.py --drones 3`.
Test one at a time with `python3 test_drone.py --drone 1` (or 0 / 2).
Use `--no-gui` for server-only Gazebo; sensor rendering still needs a working renderer.
Keep the same ROS_DOMAIN_ID in both terminals; use different IDs for simultaneous team tests.

## The six files

| File | Purpose |
| --- | --- |
| `world.sdf` | Fixed 8 m × 8 m room, a dividing wall with a 2 m doorway, two obstacles and a pink target block. |
| `drone.sdf` | Editable quadrotor, motors, Gazebo velocity controller, RGB camera and 2D lidar. Uses primitive geometry with no external meshes or downloads. |
| `start.py` | Adds one or three drones to the fixed room and starts Gazebo and ROS bridges. Temporary world files are removed on exit. |
| `test_drone.py` | Small take-off / hover / landing check using simulator height feedback. |
| `README.md` | Setup, topic names and team starting points. |
| `.gitignore` | Keeps build output and caches out of Git. |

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

- Flight: `drone.sdf` and `test_drone.py`; replace the diagnostic pilot with your flight interface.
- SLAM: add estimated odometry, sensor transforms and mapping using the lidar.
- Environment: edit `world.sdf`; agree changes with the team so comparisons use the same room.
- Vision: consume the RGB image and detect the pink block; there are no supplied detections.
- Search and coordination: add your own nodes once pose and map topics are agreed.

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
