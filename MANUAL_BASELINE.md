# Manual search baseline

A person flies one drone by keyboard to find the hidden targets, for comparison with the autonomous single-drone
mission (`room_mission_node.py --drones 1`, or Mission Control's Final Mission with one drone).

The world, the PX4 x500, its camera and the YOLO detector are the same as in the autonomous run. The differences:
a person chooses where to fly and flies it from the camera alone; there is no SLAM, no map and no 3D-VFH obstacle
avoidance; and the scorer takes the drone's pose from the simulator instead of from SLAM.

## Run one

On the Ubuntu VM, with the workspace built and the detector set up (as for the Final Mission):

```bash
python3 run_manual_baseline.py --seed 41 --pilot P1
```

It generates the world, starts Gazebo headless (so the pilot cannot see the building), PX4, the detector, the
scorer and the pilot's window. Click the window, then:

| Key | Effect |
| --- | --- |
| T / L | Take off to 1.15 m (the mission's search height) / land |
| W S / A D | Forward and back / left and right, relative to where the drone faces |
| R F | Up and down (kept between 0.5 m and 2.0 m) |
| Q E | Turn left and right |
| Space | Stop. Releasing every key, or clicking away from the window, also stops |

The window shows only the camera, with a status line: time since take-off, targets confirmed, height, and how fast
the simulation is running. The VM runs it well below real time, so the drone moves more slowly than the keys
suggest.

Close the window to end the run. The result is in `mission_runs/baselines/<time>-seed<S>-<pilot>/baseline.json`.

## What counts

- **Found:** a target is found when `target_map.py` confirms it with the autonomous mission's thresholds: 3
  detections from at least 2 camera positions 1 m apart, mean confidence at least 0.6, and a box the right size
  for the target at that distance. The pilot's window shows the count, not where they are.
- **Differences from the mission's rule:** the mission also needs the floor point to have been seen empty by its
  lidar, and no wall in its SLAM map between the camera and the target. Those need SLAM, so they are left out
  here. The pose is the simulator's true pose rather than a SLAM estimate. Say so when you compare the two.
- **Clock:** simulation time from take-off (the drone first above 0.7 m) to the last confirmation.
- **The run ends** when every target is confirmed (`all found`), the drone crashes (`crashed`, by the mission's
  `CrashWatch`: tipped over, or down without landing), or `--time-limit` passes (`time limit`, default 900 s).

## The result

| Field | Meaning |
| --- | --- |
| `outcome` | `all found`, `crashed`, `time limit` or `stopped` |
| `time_to_all_s` | Simulation seconds from take-off to the last confirmation (only when all were found) |
| `found` | Each confirmed target with `t_from_takeoff`, and `matches`: the true target it is within 1.5 m of |
| `matched_count`, `false_confirmations` | Confirmed targets that are real, and those that are not |
| `real_time_factor` | Simulation seconds per real second. The pilot thinks in real time, so report it |
| `path_m`, `max_speed_mps` | Distance flown after take-off, and the fastest speed |
| `crash`, `notes` | Why it crashed, and what happened when |

`run.json` keeps the settings and the code version; `inputs.jsonl` every key press; `logs/` each process's output.

## A fair comparison

- Use seeds that are not in `used_seeds.txt` (the detector's training worlds); the launcher refuses them.
- Give each pilot a practice run on a seed of its own first (`--practice`), then each test seed once: a second
  flight of the same world measures memory, not search.
- Run the autonomous mission on the same seeds and difficulty, and time it the same way: from take-off to its last
  confirmation.
- Keep the speed at 0.5 m/s, the autonomous search's cap, unless both sides change.
- Report `real_time_factor`. A pilot reacting in real time to a simulation at 0.2x has five real seconds for each
  simulated one, which the autonomous mission does not.

## Checks

The control maths and the scoring are tested without ROS: `python3 -m pytest test_manual_baseline.py`.
