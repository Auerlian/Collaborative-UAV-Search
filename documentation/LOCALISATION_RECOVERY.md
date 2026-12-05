# Lost localisation and recovery

How the mission notices that a drone's SLAM pose is wrong, keeps it safe and decides when it may fly again
(`explore_runner.py`). It compares SLAM with PX4's own estimate (simulated GPS and IMU). Gazebo truth is never used.
The SLAM itself (FAST-LIO, the shared backend) is Ahmad's and is not changed here.

## States

| State | When | What happens |
| --- | --- | --- |
| lost | PX4 and SLAM disagree about how far it moved in 4 s (below) | its task is dropped, PX4 lands it where it is, its lidar scans and sightings are kept out of the shared map and targets |
| holding | on the ground, SLAM not yet back | Mission Control's launch is refused |
| relocalised | SLAM is where PX4's movement since the loss puts it, within 1 m, for 3 s | it can be launched again (by Mission Control) |
| unresolved | not relocalised within 3 minutes | it stays on the ground; Mission Control shows why |

The drone's `loc_state` in the mission summary gives the cause, the state and the current SLAM/PX4 disagreement.

## Two ways to lose it

- **moved** (kidnapped): PX4 says it moved 1.5 m further than SLAM does, or PX4 reset its position by that much.
  Gazebo kidnap test, 2 Dec: moved 12 m, the drone flew on for 3 s on the wrong position and crashed.
- **slam** (diverged): SLAM says it moved 3 m further than PX4 does. Seed 111 (5 Dec): FAST-LIO ran 99 m off within
  13 s while the drone flew normally. The 3 m threshold is above a loop closure's correction, so a 1 m jump does not
  land a drone.

## Checking recovery

Before, SLAM counted as relocalised after one sample in which it had moved as far as PX4 had, in any direction. Now:

- The rotation between PX4's frame and SLAM's is fitted from the last 60 s of healthy flight (at least 2 m of
  travel, 0.5 m mean residual). SLAM must be where PX4's movement since the loss, rotated, puts it: direction as well
  as distance. Without enough travel only the distance is compared, and the note says so.
- The agreement must hold for 3 s.
- After a relaunch the rotation is fitted afresh, so a second loss is judged from the SLAM frame it has then.

## Not done

- **Relocalising is SLAM's job.** FAST-LIO does not relocalise a kidnapped drone on its own. A new SLAM session and
  a validated transform into the shared map need changes in Ahmad's SLAM and backend; this only detects, holds and
  checks. Until SLAM can relocalise, a kidnapped drone stays holding, then unresolved.
- Relaunch after relocalising is by Mission Control, not automatic.
- The shared OctoMap is built by the backend from every drone's scans: what a drone added while its SLAM was
  diverging (before the 3 m check fired) is not removed.
- It assumes PX4's estimate does not use SLAM. That held in the 2 Dec kidnap test (PX4 followed the move, SLAM did
  not). If PX4 were set to fuse SLAM, both checks would stop working.
- Not yet flown live in this form.
