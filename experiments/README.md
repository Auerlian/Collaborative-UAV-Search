# Fleet-size experiment

Run on Ubuntu with the project's existing ROS 2 Jazzy, Gazebo, PX4, SLAM, flight and YOLO dependencies installed. Build the changed ROS packages first:

```sh
cd /mnt/robotics/Collaborative-UAV-Search-taskroles/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select drone_flight slam_backend --symlink-install
```

Stop other PX4 missions first: this runner uses the same PX4 instance ports and XRCE agent. It runs sequentially and creates one five-spawn world per seed. The shared world is used for all fleet sizes, and the SDF SHA-256 is recorded for each run. Runs use CPU/light lidar and no Gazebo or RViz windows. The mission's existing policies and detector are unchanged.

```sh
cd /mnt/robotics/Collaborative-UAV-Search-taskroles
mkdir -p mission_runs/experiments/pilot
tmux new -s fleet-pilot
python3 experiments/run_scalability.py --seeds 108 111 --output mission_runs/experiments/pilot --budget-hours 24
```

If the VM cannot see the shared worktree’s Git metadata, obtain the full commit hash on the host with `git rev-parse HEAD` and add `--git-commit <full-hash>`; verify the checkout matches that hash before starting or resuming.

Detach with Ctrl-B then D; reconnect with `tmux attach -t fleet-pilot`. Stop cleanly with Ctrl-C inside tmux. Run the same command to resume; finished outcomes are skipped and interrupted runs are retried. Do not change code, seed list, order or duration when resuming the same output directory. Use a new directory for a new experiment.

Run `python3 experiments/analyse_scalability.py mission_runs/experiments/pilot` at any time. Results and process logs are saved after each attempt. The report includes failed and missing runs and compares speedups only for complete successful matched seed sets.

Confirmation time uses the original detector frame's simulation timestamp minus the mission start clock. A confirmed target is matched to simulation truth for evaluation only, using the existing dashboard matching threshold. Simulation truth does not influence the mission. A target count can be reached with false positives, so a mission may finish without matching every true target. Times for successful runs are subject to survivorship bias. The controller's existing fleet-size speed factor also affects interpretation. Two seeds are only a feasibility pilot.

The runner currently records collisions and distance as unknown, rather than guessing. ROS process liveness and clock progression are checked, but a successful startup is not proof that every requested drone became airborne; check `drones_operational` in each result. Incomplete or invalid runs must not be presented as successful pilot validation.
