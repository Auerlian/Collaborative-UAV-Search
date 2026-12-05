# Fleet-size experiment

Run on Ubuntu with the project's existing ROS 2 Jazzy, Gazebo, PX4, SLAM, flight and YOLO dependencies installed. Build the checkout's ROS packages first (FAST-LIO included: the 4 Dec pilot lost every drone on seed 111 to the LiDAR-type bug, fixed by `lidar_type: 5` and the invalid-return filter):

```sh
cd /mnt/robotics/Collaborative-UAV-Search-merge/ros2_ws
source /opt/ros/jazzy/setup.bash
grep lidar_type src/FAST_LIO_ROS2/config/sim_drone.yaml     # must say 5
colcon build --symlink-install
```

## Rerunning the report's 15 runs

Same seeds (108, 111, 127), fleet sizes 1-5, 600 s limit and order as the 4 Dec pilot. The worlds are the same buildings:
`world_geometry_sha256` hashes them without the checkout folder the generator writes into model paths (the pilot's
world files, regenerated in another checkout, differ only there). Smoke-test the hardest cases first (about 1 h each):

```sh
cd /mnt/robotics/Collaborative-UAV-Search-merge
tmux new -s fleet
python3 experiments/run_scalability.py --seeds 111 --counts 5 --output mission_runs/experiments/smoke-111-5 --git-commit <full-hash>
```

Then all 15 in a new folder (about 8-12 h at the VM's 0.13-0.2 real-time factor; resumable):

```sh
python3 experiments/run_scalability.py --seeds 108 111 127 --output mission_runs/experiments/final-15 --git-commit <full-hash>
python3 experiments/analyse_scalability.py mission_runs/experiments/final-15 \
    --compare /mnt/robotics/Collaborative-UAV-Search-taskroles/mission_runs/experiments/pilot-three-seeds-20261204
```

`report.md` then has the per-fleet-size table, the overall figures the report quotes (success, targets located, UAV
deployments lost, false confirmations) and a run-by-run before/after table that checks each pair flew the same world.
The report figure's extractor (`publication_figures/extract_experimental_results.py`, on the taskroles branch) reads
`pilot-three-seeds-20261204`: point its `exp=` line at the new folder.

A Gazebo deadlock (seen once on 5 Dec: every thread waiting, the clock stopped) is caught after 180 s without clock
progress and retried up to twice; it is recorded as an infrastructure failure, never as a mission result. A drone that
loses localisation and is cleared to fly again is listed in `localisation_lost` but not counted in `drones_lost`.

For a matched human comparison, the human seeds and limit: `--seeds 505 808 909 --mission-timeout 900 --counts 1`.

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
