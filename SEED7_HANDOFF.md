# Seed 7 Gazebo handoff

Completed locally on `integration/assigned-waypoint`, Ubuntu 24.04 / Jazzy /
Gazebo Harmonic. No push, PR or merge. AI assistance was used for integration.

## Reproduce

From the repository root:

```bash
source /opt/ros/jazzy/setup.bash
python3 generate_world.py --seed 7 --min-targets 1 \
  --extra-target-chance 0 --output /tmp/mission-world-seed-7.sdf
colcon --log-base /tmp/uav-colcon-log build \
  --base-paths ros2_ws/src/drone_slam_sim \
  --build-base /tmp/uav-build --install-base /tmp/uav-install --symlink-install
source /tmp/uav-install/setup.bash
unset SESSION_MANAGER
ros2 launch drone_slam_sim multi_sim.launch.py \
  world:=/tmp/mission-world-seed-7.sdf gui:=true rviz:=false
```

The `world` argument reads `generated_world` and `drone_spawn_0..2` from the SDF.
It retains the triangle drone model, drone1/drone2/drone3 namespaces, bridges and
flight controller. Custom worlds put all three flight nodes in assigned mode;
the triangle's room routes would be inappropriate for this geometry. All nodes
use simulation time. The original triangle path remains the default when `world`
is omitted.

In another sourced terminal, start diagnostics before mission control:

```bash
python3 seed7_evaluation.py /tmp/mission-world-seed-7.sdf \
  --ros-args -p use_sim_time:=true > /tmp/seed7-evaluation.log
python3 seed7_handoff.py --ros-args -p use_sim_time:=true
```

Run those in separate terminals because evaluation stays running. For the
single-drone doorway check, use `-p single:=true` on the handoff command.
**Reset Gazebo between single-drone and handoff runs.** The deliberately small
flight interface accepts one assignment per drone per launch. Ensure the old
Gazebo server and GUI have exited before relaunching; stopping ROS launch can
leave them behind.

The first GUI launch exited with `ICE default IO error handler doing an exit(),
errno = 32`. Unsetting the stale `SESSION_MANAGER` fixed the subsequent runs.
The GUI is on display `:1.0`, served by the existing noVNC on port 6080.

## Triangle regression

The prior recorded triangle run already completed the required mission-control
handoff: `demo-drone1-001`, ACCEPTED at 8.004 s, ARRIVED at 11.382 s. Three drones
spawned and flew their scripted routes, and `/clock` published simulation time.
The live triangle clock was checked again before the seed work. Keep this path:

```bash
ros2 launch drone_slam_sim multi_sim.launch.py gui:=true rviz:=false assigned_drone:=drone1
# Another sourced terminal:
ros2 run drone_slam_sim assignment_demo --ros-args -p use_sim_time:=true
```

This original regression path retains its original truth-based flight feedback.
The seed-7 path uses command odometry instead; truth is only evaluation input.

## Route and clearance

Known seed spawn poses (x, y, z, yaw):

- drone1: `(5.85, -3.90, 0.06, 0)`
- drone2: `(9.10, -3.90, 0.06, 3.1416)`
- drone3: `(5.85, -5.90, 0.06, 3.1416)`

The room 10 → room 11 doorway is at y=-3.0, x=7.444, 1.0 m wide,
2.1 m high. Drone1 climbs to z=1.0 at its pad, moves to `(7.444,-3.9,1.0)`,
then crosses to `(7.444,-1.8,1.0)`. Drone2 climbs at its own pad, aligns at
`(7.444,-3.9,1.0)`, then crosses to the distinct viewpoint `(7.444,-2.6,1.0)`.
It starts only after drone1 arrives. Drone3 holds at its pad.

Offline checked centreline clearance with a conservative envelope (horizontal
half-width .35 m, vertical half-height .12 m): walls .150 m, ceiling 1.380 m,
furniture .430 m. The evaluation script checks the live trajectory against all
SDF collision boxes, including rotated furniture conservatively enclosed in
world-aligned boxes. Live minima over the handoff run:

| Drone | Walls | Ceiling | Furniture |
|---|---:|---:|---:|
| drone1 | .0567 m | 1.3428 m | .4167 m |
| drone2 | .0748 m | 1.3423 m | .4151 m |

These are clearance measurements, not obstacle avoidance. Known resting-floor
contact is excluded until the drone reaches .3 m. The seed's .06 m starting
height settles to about .075 m in Gazebo; command odometry does not measure this.
The stationary final truth poses were approximately `(7.4456,-1.8012,1.0126)`
and `(7.4445,-2.6008,1.0149)`. Both viewpoints were reached within the flight
controller's .15 m arrival tolerance. Exactly one cmd_vel publisher was observed
for each drone. Flight subscribes to pose_estimate, assignment and clock; no
truth subscription exists in the seed flight nodes.

## Observed handoff

The standalone seed test completed `seed7-door-001` at 129.120 s. A fresh seed
world then completed the two-drone handoff, with these simulation-clock events:

```text
15.316  drone1 ACCEPTED  seed7-door-001
25.400  drone1 ARRIVED   seed7-door-001
25.400  MOCK SIGHTING from drone1
25.400  allocation_decision uav-2; uav-1 excluded: reporter cannot verify its own sighting
26.000  drone2 ACCEPTED  verify-seed7-candidate/attempt-1
35.340  drone2 ARRIVED   verify-seed7-candidate/attempt-1
35.344  MOCK SECOND-VIEW CONFIRMATION
35.344  second_view_confirmed candidate=seed7-candidate verifier=uav-2
35.344  assignment_succeeded attempt=verify-seed7-candidate/attempt-1
35.344  target_verified candidate=seed7-candidate reporter=uav-1
35.344  objective_met candidate=seed7-candidate
```

`uav-1` maps to `drone1`, `uav-2` to `drone2`. The script reuses the existing
example's explicit fixture helpers; the real Collaboration, TaskScheduler and
kernel enforce reporter exclusion, attempt identity and verification evidence.
Flight ACCEPTED drives the attempt's ACCEPTED/APPLIED reports; flight ARRIVED
permits the second-view fixture and SUCCEEDED report. The candidate is checked
for `confirmed`, rather than assigned that state by the adapter. No Complete,
landing, recovery or further mission stage is sent after this milestone.

## Mocked versus live

Live: Gazebo spawning and motion, clock, ROS assignment transport, flight control
and correlated arrival, evaluation positions and clearance, scheduler choice,
and collaboration/kernel verification transitions. The same flight node owns
velocity control throughout.

Mocked: checked waypoint lists and route costs (no search planner); fleet poses,
health and inspection capabilities; Start acknowledgements; the first sighting,
second-view confirmation and image evidence references. No real target was
detected. Seed 7's generated target location is not used by mission control.
The demo refreshes its checked route fixture each simulation second during
verification. The scheduler still checks freshness when the Finder reports success.

Localisation is explicitly **MOCK command odometry**, initialised from known
spawn frames and integrating body commands with simulation time. `kiss_icp` was
not installed (`ros2 pkg prefix kiss_icp` returned `Package not found`). This is
not sensor localisation or SLAM, and collision or command delay can invalidate
it. Truth is read only by diagnostics/evaluation, never fed back into the seed
flight or mission-control nodes. The scheduler's fixture motion limits and map
are mock records; this demo does not claim a general policy-enforcing executor.

Checks: package builds; Python compilation with warnings treated as errors;
`git diff --check`; 85 existing collaboration/task-assignment tests passed;
single-drone and two-drone Gazebo runs completed. Private logs and screenshots
are in `collaboration-features/` via `.git/info/exclude`. Generated SDF and build
outputs stay under `/tmp`; none are committed.
