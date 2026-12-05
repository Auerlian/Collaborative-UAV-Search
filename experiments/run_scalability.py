#!/usr/bin/env python3
"""Run matched, sequential Gazebo fleet-size experiments on Ubuntu."""
from __future__ import annotations
import argparse
import hashlib
import json
import os
from pathlib import Path
import random
import re
import signal
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
import mission_launchers as ml
from mission_live_feed import mission_targets, true_targets


def save(path, obj):
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(path.suffix + '.tmp')
    tmp.write_text(json.dumps(obj, indent=2) + '\n')
    tmp.replace(path)


def load(path):
    try:
        return json.loads(path.read_text())
    except (OSError, ValueError):
        return None


def world_geometry_sha256(world):
    """Hash of the world with checkout folders removed: the generator writes absolute model paths, so the same seed
    generated in two checkouts (or on two machines) has a different file hash but the same building and targets."""
    text = world.read_text()
    text = re.sub(r'(<uri>)[^<]*?/(models/)', r'\1\2', text)
    return hashlib.sha256(text.encode()).hexdigest()


class MissionRecord:
    """Reads mission.json while the mission rewrites it on a shared folder; a failed read gives the last good copy
    (a half-written file once ended a pilot run as "did not start"). A stuck record is still caught by the clock check."""
    def __init__(self, path):
        self.path, self.last = path, None

    def read(self):
        record = load(self.path)
        if record is not None:
            self.last = record
        return self.last


def remember(processes, seen):
    table = ml.process_table()
    for process in processes:
        seen.update(ml.descendants(process.pid, table))


def stop(processes, seen):
    remember(processes, seen)
    for process in reversed(processes):
        if process.poll() is None:
            try:
                os.killpg(process.pid, signal.SIGINT)
            except ProcessLookupError:
                pass
    deadline = time.monotonic() + 90
    for process in reversed(processes):
        try:
            process.wait(timeout=max(0.01, deadline - time.monotonic()))
        except subprocess.TimeoutExpired:
            try:
                os.killpg(process.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            process.wait()
    for sig in (signal.SIGTERM, signal.SIGKILL):
        table = ml.process_table()
        alive = [pid for pid, started in seen if table.get(pid, (None, None))[1] == started]
        for pid in alive:
            try:
                os.kill(pid, sig)
            except (ProcessLookupError, PermissionError):
                pass
        if alive:
            time.sleep(3)


def execute(seed, count, world, output, args):
    run_id = f'seed-{seed}-drones-{count}'
    out = output / 'runs' / run_id
    out.mkdir(parents=True, exist_ok=True)
    options = {'seed_mode': 'explicit', 'seed': seed, 'drones': count, 'gazebo_gui': False,
               'slow_machine': True, 'px4_dir': args.px4_dir, 'detector': True}
    plan = ml.combined_plan('mission', options, output)
    mission_out = Path(plan['record']['mission_record']).parent
    world_hash = hashlib.sha256(world.read_bytes()).hexdigest()
    result = {'run_id': run_id, 'seed': seed, 'drones': count, 'world_sha256': world_hash,
              'world_geometry_sha256': world_geometry_sha256(world),
              'git_commit': args.commit, 'status': 'infrastructure_failure', 'reason': None,
              'mission_directory': str(mission_out), 'target_total': len(true_targets(world)),
              'confirmed_targets': 0, 'matched_targets': 0, 'confirmation_times_s': [],
              'time_all_targets_s': None, 'mission_time_s': None, 'wall_seconds': None,
              'mission_wall_seconds': None, 'real_time_factor': None, 'drones_operational': [],
              'drones_lost': None, 'drones_crashed': [], 'localisation_lost': [], 'localisation_unresolved': [],
              'false_confirmations': 0, 'distance_m': None, 'collisions': None}
    crashed, loc_lost = set(), set()
    mission_record = MissionRecord(mission_out / 'mission.json')
    processes, seen = [], set()
    started = time.monotonic()
    mission_wall_start = None
    last_clock = None
    clock_changed = time.monotonic()
    try:
        for step in plan['steps']:
            if step.name in ('generate', 'rviz', 'live_feed'):
                continue
            for _ in range(int(step.delay_s)):
                remember(processes, seen)
                time.sleep(1)
            step.argv = [str(world) if str(a) == 'world.sdf' else a for a in step.argv]
            env = dict(os.environ, PYTHONUNBUFFERED='1', **step.env)
            env['ROS_DOMAIN_ID'] = str(args.ros_domain)
            with (out / f'{step.name}.log').open('ab') as log:
                proc = subprocess.Popen(ml.command_for(step), cwd=ROOT, env=env, stdout=log,
                                        stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                                        start_new_session=True)
            processes.append(proc)
            if proc.poll() is not None:
                raise RuntimeError(f'{step.name} exited during startup with code {proc.returncode}')
        deadline = time.monotonic() + args.startup_timeout
        while True:
            now = time.monotonic()
            remember(processes, seen)
            bad = [(p.pid, p.returncode) for p in processes if p.poll() is not None]
            if bad:
                raise RuntimeError(f'process exited unexpectedly: {bad}')
            record = mission_record.read()
            if record and record.get('sim_start_t') is not None:
                if mission_wall_start is None:
                    mission_wall_start = now
                t = float(record['t'])
                if t != last_clock:
                    last_clock, clock_changed = t, now
                elif now - clock_changed > args.clock_timeout:
                    raise RuntimeError('simulation clock or mission record stopped progressing')
                targets = mission_targets(record.get('targets'), true_targets(world)) or {}
                found = targets.get('found', [])
                matched = {x.get('matches') for x in found if x.get('matches')}
                confirmed = sorted(float(x['confirmed_t']) - float(record['sim_start_t'])
                                   for x in found if x.get('confirmed_t') is not None)
                drones = record.get('drones', {})
                crashed |= {name for name, d in drones.items() if d.get('crashed')}
                loc_lost |= {name for name, d in drones.items() if d.get('loc_lost')}
                # A drone is lost if it crashed or is still lost (localisation) now; one that lost localisation and
                # was cleared to fly again (documentation/LOCALISATION_RECOVERY.md) is listed but not counted.
                unresolved = {name for name, d in drones.items() if d.get('loc_lost')}
                result.update(mission_time_s=t, confirmed_targets=targets.get('found_count', 0),
                              matched_targets=len(matched), confirmation_times_s=confirmed,
                              false_confirmations=max(0, targets.get('found_count', 0) - len(matched)),
                              drones_operational=sorted(set(result['drones_operational']) |
                                  {name for name, d in drones.items() if d.get('airborne')}),
                              drones_crashed=sorted(crashed), localisation_lost=sorted(loc_lost),
                              localisation_unresolved=sorted(unresolved - crashed),
                              drones_lost=len(crashed | unresolved))
                if len(matched) == result['target_total'] and result['target_total'] > 0:
                    first_per_target = {}
                    for item in found:
                        name, stamp = item.get('matches'), item.get('confirmed_t')
                        if name and stamp is not None:
                            relative = float(stamp) - float(record['sim_start_t'])
                            first_per_target[name] = min(relative, first_per_target.get(name, relative))
                    result.update(status='success', time_all_targets_s=max(first_per_target.values()), reason=None)
                    break
                if record.get('finished'):
                    result.update(status='mission_failure', reason='mission ended with unmatched targets')
                    break
                if t >= args.mission_timeout:
                    result.update(status='timeout', reason='simulation time limit reached')
                    break
            elif now >= deadline:
                raise RuntimeError('mission did not start before startup timeout')
            if now >= args.end_by:
                result.update(status='interrupted', reason='overall time budget reached')
                break
            time.sleep(2)
    except (Exception, KeyboardInterrupt) as e:
        result['reason'] = f'{type(e).__name__}: {e}'
        if isinstance(e, KeyboardInterrupt):
            result['status'] = 'interrupted'
    finally:
        ended = time.monotonic()
        stop(processes, seen)
        result['wall_seconds'] = round(ended - started, 2)
        if mission_wall_start is not None:
            result['mission_wall_seconds'] = round(ended - mission_wall_start, 2)
            if result['mission_wall_seconds'] and result['mission_time_s'] is not None:
                result['real_time_factor'] = result['mission_time_s'] / result['mission_wall_seconds']
        save(out / 'result.json', result)
    return result


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--seeds', type=int, nargs='+', required=True)
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--px4-dir', default='/mnt/robotics/PX4-Autopilot')
    p.add_argument('--mission-timeout', type=float, default=600)
    p.add_argument('--startup-timeout', type=float, default=300)
    p.add_argument('--clock-timeout', type=float, default=180,
                   help='Wall seconds without mission-clock progress before a run is an infrastructure failure '
                        '(Gazebo occasionally deadlocks; such runs are retried, not scored)')
    p.add_argument('--infra-retries', type=int, default=2, help='Retries only for infrastructure failures')
    p.add_argument('--counts', type=int, nargs='+', default=[1, 2, 3, 4, 5], choices=range(1, 6),
                   help='Fleet sizes to fly (default 1-5); a subset is for smoke tests')
    p.add_argument('--budget-hours', type=float, default=24)
    p.add_argument('--order-seed', type=int, default=20261204)
    p.add_argument('--ros-domain', type=int, default=91)
    p.add_argument('--git-commit', help='Exact commit, required when shared worktree Git metadata is unavailable')
    args = p.parse_args()
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))
    if args.infra_retries < 0:
        p.error('--infra-retries cannot be negative')
    if len(set(args.seeds)) != len(args.seeds):
        p.error('seeds must be unique')
    args.output = args.output.resolve()
    args.output.mkdir(parents=True, exist_ok=True)
    args.end_by = time.monotonic() + args.budget_hours * 3600
    if args.git_commit:
        if len(args.git_commit) != 40 or any(c not in '0123456789abcdef' for c in args.git_commit):
            p.error('--git-commit must be a full lowercase commit hash')
        args.commit = args.git_commit
    else:
        try:
            args.commit = subprocess.check_output(['git', 'rev-parse', 'HEAD'], cwd=ROOT, text=True, stderr=subprocess.DEVNULL).strip()
        except subprocess.CalledProcessError:
            p.error('Git metadata unavailable: supply the verified full hash with --git-commit')
    manifest = {'seeds': args.seeds, 'order_seed': args.order_seed, 'mission_timeout': args.mission_timeout,
                'commit': args.commit, 'counts': sorted(args.counts), 'infra_retries': args.infra_retries}
    existing = load(args.output / 'manifest.json')
    if existing and existing != manifest:
        p.error('output manifest differs; use a new output directory')
    save(args.output / 'manifest.json', manifest)
    for seed in args.seeds:
        world = args.output / 'worlds' / f'seed-{seed}.sdf'
        world.parent.mkdir(parents=True, exist_ok=True)
        if not world.exists():
            subprocess.run([sys.executable, str(ROOT / 'generate_world.py'), '--seed', str(seed),
                            '--spawn-count', '5', '--output', str(world)], check=True, cwd=ROOT)
        order = list(range(1, 6))
        random.Random(f'{args.order_seed}:{seed}').shuffle(order)
        order = [n for n in order if n in args.counts]
        for count in order:
            path = args.output / 'runs' / f'seed-{seed}-drones-{count}' / 'result.json'
            previous = load(path)
            if previous and previous.get('status') != 'interrupted':
                print(f'Skipping completed {seed}/{count}', flush=True)
                continue
            if time.monotonic() >= args.end_by:
                print('Time budget reached', flush=True)
                return 0
            print(f'Starting seed {seed}, {count} drones', flush=True)
            for attempt in range(args.infra_retries + 1):
                result = execute(seed, count, world, args.output, args)
                result['attempt'] = attempt + 1
                save(path.parent / f'attempt-{attempt+1}.json', result)
                save(path, result)
                print(json.dumps(result), flush=True)
                if result['status'] != 'infrastructure_failure' or attempt >= args.infra_retries:
                    break
                print(f'Retrying infrastructure failure for {seed}/{count}', flush=True)
            if result['status'] == 'interrupted':
                return 1
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
