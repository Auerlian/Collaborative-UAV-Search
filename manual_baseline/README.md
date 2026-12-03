# Manual search baseline

A person flies one drone by keyboard to find the hidden targets, for comparison with the autonomous single-drone
mission (`room_mission_node.py --drones 1`, or Mission Control's Final Mission with one drone).

The world, the PX4 x500 and its camera are the same as in the autonomous run. The differences: a person chooses
where to fly, flies it from the camera alone, and is the detector, pressing C on seeing a target; there is no SLAM,
no map, no YOLO and no 3D-VFH obstacle avoidance; and the scorer takes the drone's pose from the simulator.

## Run one

On Ubuntu 24.04 with ROS 2 Jazzy, with the workspace built (`setup_env.py`), from the repository root:

```bash
python3 manual_baseline/run.py --seed 41 --pilot P1
```

It generates the world, starts Gazebo headless (so the pilot cannot see the building), PX4, the scorer and the
pilot's window. Click the window, then:

| Key | Effect |
| --- | --- |
| T / L | Take off to 1.15 m (the mission's search height) / land |
| W S / A D | Forward and back / left and right, relative to where the drone faces |
| R F | Up and down (kept between 0.5 m and 2.0 m) |
| Q E | Turn left and right |
| Space | Stop. Releasing every key, or clicking away from the window, also stops |
| C | "I can see a target." The window answers: TARGET FOUND, Already found that one, or No target there |

The window shows only the camera, with a status line: time since take-off, targets found, height, and how fast the
simulation is running.

On a machine without an NVIDIA GPU, `start.py` normally holds the simulation to 0.2x real time and drops the camera
to 2 Hz with its light lidar. The launcher instead asks for real time (`--rtf 1.0`) and a minimal lidar (32x2 at
1 Hz, which nothing here uses), so the camera keeps its 5 Hz and Gazebo runs as fast as the machine allows.

Close the window to end the run. The result is in `manual_baseline/runs/<time>-seed<S>-<pilot>/baseline.json`.

## What counts

- **Found:** the pilot presses C. The drone carries a second, invisible camera: a Gazebo segmentation camera at
  the same mount and field of view as the one the pilot sees (320x240 at 5 Hz). Each target in the world has its
  own label, so this camera reports exactly how many pixels of each target are in view and not hidden by walls or
  furniture. A press finds every not-yet-found target that had at least 30 visible pixels (about 120 in the pilot's
  640x480 view) in the second before the press, within 7 m (the autonomous detector's range).
- **Wrong presses:** a press with no new target in view is a false claim. It costs nothing but is recorded
  (`false_claims`), so report it: a pilot who presses all the time is searching differently from one who presses
  when sure.
- **Not the same detector:** the autonomous mission needs YOLO to confirm a target from two viewpoints; here a
  person's eyes do it, checked against the simulator. Say so when you compare the two.
- **Clock:** simulation time from take-off (the drone first above 0.7 m) to the press that finds the last target.
- **The run ends** when every target is found (`all found`), the drone crashes (`crashed`, by the mission's
  `CrashWatch`: tipped over, or down without landing), or `--time-limit` passes (`time limit`, default 900 s).

## The result

| Field | Meaning |
| --- | --- |
| `outcome` | `all found`, `crashed`, `time limit` or `stopped` |
| `time_to_all_s` | Simulation seconds from take-off to the press that found the last target (only when all were found) |
| `found` | Each target found, with `t_from_takeoff`, its visible `pixels` and `distance_m` when the pilot pressed |
| `claims_count`, `false_claims` | Presses while flying, and those with no new target in view |
| `claims` | Every press: what was visible, and what was in view but too small or far to count |
| `rule` | The pixel, range and time-window thresholds used |
| `real_time_factor` | Simulation seconds per real second. The pilot thinks in real time, so report it |
| `path_m`, `max_speed_mps` | Distance flown after take-off, and the fastest speed |
| `crash`, `notes` | Why it crashed, and what happened when |

## Where the data goes

Each run gets its own folder, named by its start time (UTC), seed and pilot, with `-practice` on practice runs:

```
manual_baseline/runs/<YYYYMMDDTHHMMSSZ>-seed<S>-<pilot>[-practice]/
  baseline.json   the result (above); rewritten every second, so a crash or Ctrl+C still leaves one
  run.json        the settings (seed, difficulty, pilot, practice, speed, time limit, rtf) and the code version:
                  commit, branch and any changed files
  world.sdf       the exact world flown, with its targets labelled; baseline.json's world_sha256 identifies it
  drone_1.sdf     the drone model with its check camera
  inputs.jsonl    every key press and release, with simulation and wall time, one JSON object per line
  logs/           each process's output: px4_fleet (Gazebo and PX4), scorer, pilot, check_bridge, generate
```

A run is about 300 KB. `runs/` is ignored by git, so runs stay on the machine that flew them until they
are copied off (for example with `scp -r <user>@<host>:<repo>/manual_baseline/runs .`).

`run.json` records the exact code only when the baseline files are committed on that machine; otherwise its
`changed_files` lists what differed from the commit.

Not recorded yet: the drone's flight path (only `path_m`, its length), and a summary across runs. Leave practice
runs out of results; their folder names and `run.json` mark them.

## A fair comparison

- Use seeds that are not in `used_seeds.txt` (the detector's training worlds, which the autonomous runs should
  avoid); the launcher refuses them.
- Give each pilot a practice run on a seed of its own first (`--practice`), then each test seed once: a second
  flight of the same world measures memory, not search.
- Run the autonomous mission on the same seeds and difficulty, and time it the same way: from take-off to its last
  confirmation.
- If the pixel threshold is changed (`scorer.py --min-pixels`), keep it the same for every pilot.
- Keep the speed at 0.5 m/s, the autonomous search's cap, unless both sides change.
- Report `real_time_factor`. A pilot reacting in real time to a slowed simulation has more real seconds for each
  simulated one than the autonomous mission needs. Note the autonomous runs' speed as well: on a CPU-only machine
  `start.py` caps those at 0.2x.

## Checks

The control maths, the scoring and the world and drone set-up are tested without ROS:

```bash
python3 -m pytest manual_baseline
```

## The files

| File | What it does |
| --- | --- |
| `run.py` | Starts one run: generates and labels the world, then starts the simulation, the check-camera bridge, the scorer and the pilot's window, and stops them all at the end |
| `pilot.py` | The pilot's window: the camera, the status line, and keyboard flight through PX4 offboard velocity |
| `scorer.py` | Times the run, checks each C press against the segmentation camera, watches for crashes and writes `baseline.json` |
| `repo.py` | Everything used from the rest of the repository (below) |
| `test_manual_baseline.py` | The tests |
| `runs/` | One folder per run (not in git) |

## What it uses from the rest of the repository

All of it goes through `repo.py`, so if the repository is reorganised that is the one file to update.

- **Shared with the autonomous mission, on purpose:** `mission_flight.CrashWatch` (what counts as a crash) and
  `target_map`'s target height and 7 m detector range. Both sides must be judged the same way.
- **Simulation:** `start.py` (Gazebo, PX4 and the ROS bridge; the baseline relies on its `--lidar minimal`
  profile), `generate_world.py`, `drones/drone_1.sdf`, `setup_env.py` (to find PX4) and the built `ros2_ws`
  (for `px4_msgs`).
- **Seeds:** `used_seeds.txt`, the detector's training worlds, which are refused.
