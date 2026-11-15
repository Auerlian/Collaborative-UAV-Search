# Local assigned-waypoint milestone

Build from the repository root (Ubuntu 24.04 / ROS 2 Jazzy / Gazebo Harmonic):

```bash
source /opt/ros/jazzy/setup.bash
colcon --log-base /tmp/uav-colcon-log build --base-paths ros2_ws/src/drone_slam_sim --build-base /tmp/uav-build --install-base /tmp/uav-install --symlink-install
source /tmp/uav-install/setup.bash
ros2 launch drone_slam_sim multi_sim.launch.py gui:=true rviz:=false
```

Baseline verified: all three entities spawned, took off, and traversed doors and
room centres on their scripted routes. `/clock` published simulation time. GUI
rendered on display `:1.0` served by the existing noVNC on port 6080.
Stop the baseline and ensure its Gazebo server and GUI have exited before restarting.

For the handoff, replace the launch command with:

```bash
ros2 launch drone_slam_sim multi_sim.launch.py gui:=true rviz:=false assigned_drone:=drone1
```

In another sourced terminal:

```bash
ros2 run drone_slam_sim assignment_demo --ros-args -p use_sim_time:=true
```

The missing interfaces were assignment input and correlated flight status. This
minimal demonstration uses `std_msgs/String` JSON on `/drone1/assignment` and
`/drone1/assignment_status`. Goal fields: `assignment_id`, `drone`, `frame_id`
(`world`), `x`, `y`, `z` in metres. Status fields: `assignment_id`, `drone`,
`status` (`ACCEPTED` or `ARRIVED`), `sim_time_ns` from the ROS simulation clock.
The demo retries the same goal until accepted. Identical retries replay status;
a different assignment cannot replace the one active assignment. Restart for a
new assignment. Assigned mode holds until a goal, flies with the existing
acceleration-limited controller and arrival check, then hovers. Each drone retains
exactly one cmd_vel publisher. Other drones keep their baseline routes.

Clean Gazebo run, assignment `demo-drone1-001`, waypoint `(1.0, 0.0, 1.2)`:

```text
ACCEPTED sim_time_ns=8004000000
ARRIVED  sim_time_ns=11382000000
```

Mocked inputs / limits: mission control uses a fixed candidate and fixed drone
selection, rather than the pure-Python fleet assignment/search pipeline. Known
world frame and starting pads are assumed. Flight still uses the baseline
simulator odometry internally; no localisation integration or obstacle avoidance
is claimed. Mission control subscribes only to assignment status (and `/clock`),
never simulator truth. The goal is a short within-room demonstration, not a
general navigation interface. No cancellation, recovery, durable transport, or
fleet integration is included.

Bundle verified: feature tip `7718695f61e93ea7235b445607a1278f06a244fc`, prerequisite
`87ea2de437a8a66ec9eca8c117a4f9e6f2c904a9` exists locally from offline history.
Imported into `bundle/feature/multi-agent-collaboration`; the pre-existing local
feature branch already matched. Added a separate `github` remote preserving
`origin`. GitHub fetch failed because credentials are unavailable for this repo;
no claim is made that GitHub history was freshly fetched.

Run logs and screenshot are private in `collaboration-features/`, excluded using
`.git/info/exclude`. No push, PR, or merge was performed. AI assistance was used
for this local integration and verification.
