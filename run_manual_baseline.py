"""Run one manual search baseline: a person flies one drone by keyboard to find the targets.

    python3 run_manual_baseline.py --seed 41 --pilot P1

It generates the world and labels its targets, then starts Gazebo with one PX4 drone (start.py, headless so the
pilot cannot see the building), a bridge for the target-check camera, the scorer (manual_baseline.py) and the pilot's
window (manual_pilot.py). There is no SLAM, YOLO, mission node or drone_flight: the person flies from the camera and
presses C when they see a target, and the scorer checks the press against a segmentation camera mounted with the
drone's camera. Closing the window, or Ctrl+C here, stops everything.

Each run gets a folder, mission_runs/baselines/<time>-seed<S>-<pilot>/, holding the world, run.json (the settings
and the code version), baseline.json (the result), drone_1.sdf (the drone with its check camera), inputs.jsonl (every key) and logs/ (each process's
output).

Seeds in used_seeds.txt made the detector's training images. The autonomous runs should not use them, so to compare
on the same worlds they are refused here too. Give each pilot each seed once, and a practice seed of its own first.
"""
from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import shlex
import signal
import subprocess
import sys
import time

import manual_baseline as mb
import mission_launchers as ml

ROOT = Path(__file__).resolve().parent
RUNS = ROOT / 'mission_runs' / 'baselines'
READY_TEXT = 'Started 1 drone'
READY_TIMEOUT_S = 180.0
SETTLE_S = 10.0                # PX4 finishes its start-up checks after Gazebo reports the drone


def used_seeds() -> set[int]:
    path = ROOT / 'used_seeds.txt'
    if not path.is_file():
        return set()
    return {int(v) for v in path.read_text().split() if v.strip().lstrip('-').isdigit()}


def shell(argv, ros: bool) -> list:
    """Like mission_launchers.command_for: ROS steps run through bash with Jazzy and the workspace sourced."""
    if not ros:
        return [str(a) for a in argv]
    sources = [f'source {shlex.quote(str(ml.ROS_SETUP))}']
    if ml.WORKSPACE_SETUP.is_file():
        sources.append(f'source {shlex.quote(str(ml.WORKSPACE_SETUP))}')
    return ['bash', '-c', ' && '.join(sources + ['exec ' + ' '.join(shlex.quote(str(a)) for a in argv)])]


class Processes:
    def __init__(self, logs: Path):
        self.logs = logs
        self.running = []

    def start(self, name: str, argv, ros: bool = True, foreground: bool = False):
        log = (self.logs / f'{name}.log').open('w')
        print(f'starting {name}: {" ".join(str(a) for a in argv)}', flush=True)
        proc = subprocess.Popen(shell(argv, ros), cwd=ROOT, stdout=log, stderr=subprocess.STDOUT,
                                start_new_session=True)
        self.running.append((name, proc, log))
        return proc

    def check(self, ignore=()):
        for name, proc, _ in self.running:
            if name not in ignore and proc.poll() is not None:
                raise RuntimeError(f'{name} stopped (exit {proc.returncode}); see {self.logs / (name + ".log")}')

    def stop(self):
        for name, proc, log in reversed(self.running):
            if proc.poll() is None:
                os.killpg(proc.pid, signal.SIGINT)
        deadline = time.monotonic() + 25
        for name, proc, log in reversed(self.running):
            try:
                proc.wait(timeout=max(0.1, deadline - time.monotonic()))
            except subprocess.TimeoutExpired:
                print(f'{name} did not stop: killing it', flush=True)
                os.killpg(proc.pid, signal.SIGKILL)
            log.close()


def wait_for(path: Path, text: str, timeout: float, procs: Processes) -> None:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        procs.check()
        if path.is_file() and text in path.read_text(errors='replace'):
            return
        time.sleep(1)
    raise RuntimeError(f'"{text}" did not appear in {path} within {timeout:.0f} s')


def git_version() -> dict:
    def run(*args):
        return subprocess.run(['git', *args], cwd=ROOT, capture_output=True, text=True).stdout.strip()
    return {'commit': run('rev-parse', 'HEAD'), 'branch': run('branch', '--show-current'),
            'changed_files': run('status', '--porcelain').splitlines()}


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--seed', type=int, required=True)
    parser.add_argument('--pilot', required=True, help='who flies: a label such as P1, not a full name')
    parser.add_argument('--difficulty', choices=('easy', 'medium', 'hard'), default='hard')
    parser.add_argument('--practice', action='store_true', help='mark the run as practice (not a result)')
    parser.add_argument('--time-limit', type=float, default=900.0, help='simulation seconds after take-off')
    parser.add_argument('--speed', type=float, default=0.5, help='pilot horizontal speed, m/s (the mission caps 0.5)')
    parser.add_argument('--rtf', type=float, default=1.0,
                        help='Gazebo real-time target. start.py holds CPU-only machines to 0.2; this asks for '
                             'real time, and Gazebo runs as close to it as the machine allows')
    parser.add_argument('--px4-dir', type=Path, default=None)
    parser.add_argument('--allow-training-seed', action='store_true', help='allow a seed from used_seeds.txt')
    args = parser.parse_args(argv)

    if args.seed in used_seeds() and not args.allow_training_seed:
        parser.error(f'seed {args.seed} made detector training images (used_seeds.txt); choose another')
    px4 = args.px4_dir or ml.px4_dir({})

    stamp = time.strftime('%Y%m%dT%H%M%SZ', time.gmtime())
    run = RUNS / f'{stamp}-seed{args.seed}-{args.pilot}{"-practice" if args.practice else ""}'
    logs = run / 'logs'
    logs.mkdir(parents=True)
    world = ROOT / 'world.sdf'                 # start.py reads the generated world here
    settings = {'seed': args.seed, 'difficulty': args.difficulty, 'practice': args.practice, 'speed_mps': args.speed,
                'pose_source': 'gazebo ground truth', 'slam': False, 'detection': 'pilot presses C, checked by '
                'segmentation camera', 'lidar': 'minimal', 'target_rtf': args.rtf, 'px4_dir': str(px4)}
    (run / 'run.json').write_text(json.dumps({'kind': 'manual-baseline', 'pilot': args.pilot, **settings,
                                              'time_limit_s': args.time_limit, 'started_utc': stamp,
                                              'code': git_version()}, indent=1))

    subprocess.run([sys.executable, 'generate_world.py', '--seed', str(args.seed), '--target-difficulty',
                    args.difficulty, '--output', str(world)], cwd=ROOT, check=True,
                   stdout=(logs / 'generate.log').open('w'), stderr=subprocess.STDOUT)
    targets = mb.label_targets(world)
    if not targets:
        raise SystemExit(f'{world} has no targets')
    (run / 'world.sdf').write_bytes(world.read_bytes())
    mb.add_check_camera(ROOT / 'drones' / 'drone_1.sdf', run / 'drone_1.sdf')
    os.environ['GZ_PARTITION'] = f'manual_baseline_{os.getpid()}'   # start.py and the bridge share this

    procs = Processes(logs)
    try:
        procs.start('px4_fleet', ['python3', 'start.py', '--drones', '1', '--world', 'world.sdf', '--px4-dir', px4,
                                  '--model', run / 'drone_1.sdf', '--no-gui', '--lidar', 'minimal', '--rtf',
                                  str(args.rtf)])
        # minimal: nothing here uses the lidar, and it keeps the camera at its own 5 Hz (light drops it to 2 Hz)
        wait_for(logs / 'px4_fleet.log', READY_TEXT, READY_TIMEOUT_S, procs)
        time.sleep(SETTLE_S)
        procs.start('check_bridge', ['ros2', 'run', 'ros_gz_bridge', 'parameter_bridge',
                                     f'{mb.LABELS_TOPIC}@sensor_msgs/msg/Image[gz.msgs.Image'])
        procs.start('scorer', ['python3', 'manual_baseline.py', '--world', run / 'world.sdf', '--out', run,
                               '--pilot', args.pilot, '--time-limit', str(args.time_limit),
                               '--settings', json.dumps(settings)])
        time.sleep(3)
        procs.check()
        pilot = procs.start('pilot', ['python3', 'manual_pilot.py', '--out', run, '--speed', str(args.speed)])
        print(f'\nThe pilot window is open. Click it, T to take off, C when you see a target. '
              f'Results: {run}/baseline.json\n', flush=True)
        while pilot.poll() is None:
            procs.check(ignore={'pilot'})       # the simulation, bridge or scorer stopping ends the run
            time.sleep(1)
    except KeyboardInterrupt:
        print('stopping', flush=True)
    except RuntimeError as error:
        print(f'error: {error}', file=sys.stderr, flush=True)
    finally:
        procs.stop()
    result = run / 'baseline.json'
    if result.is_file():
        r = json.loads(result.read_text())
        print(f'{r.get("outcome")}: {r.get("found_count")} of {r.get("targets_total")} found, '
              f'{r.get("false_claims")} false presses, time to all {r.get("time_to_all_s")} s, run {run}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
