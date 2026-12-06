"""60-second CPU-only multi-drone benchmark and dropped-message analytics.

Supports:
  --mode slam-sim : Gazebo (LIBGL_ALWAYS_SOFTWARE=1) + ros_gz_bridge + 3x drone_slam_sim
                    + 3x FAST-LIO2 + 3x keyframe_processor + slam_backend + octomap_server.
                    (Runs without PX4-Autopilot.)
  --mode full     : Full PX4 + start.py (--cpu-mode: 0.25x RTF, mandatory light LiDAR)
                    + multi_slam_stack + 3x drone_flight + room_mission_node + detector.
"""
from __future__ import annotations

import argparse
from collections import defaultdict
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time

ROOT = Path(__file__).resolve().parent


def _run_monitor(duration_s: float, drones: int, mode: str, out_json: Path) -> None:
    import rclpy
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import (
        QoSDurabilityPolicy,
        QoSHistoryPolicy,
        QoSProfile,
        QoSReliabilityPolicy,
        qos_profile_sensor_data,
    )
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import Imu, PointCloud2, Image
    from nav_msgs.msg import Odometry, Path as NavPath
    from geometry_msgs.msg import Twist
    from std_msgs.msg import String
    from visualization_msgs.msg import MarkerArray
    from drone_measurements.msg import Keyframe
    if mode == 'full':
        from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint

    rclpy.init()
    node = Node(
        'cpu_benchmark_monitor',
        parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, False)],
    )

    stats = defaultdict(lambda: {
        'count': 0,
        'first_wall': None,
        'last_wall': None,
        'stamps_s': [],
        'gaps_dropped': 0,
        'max_gap_s': 0.0,
    })
    lock = threading.Lock()
    clock_stamps = []

    expected_hz = {
        '/clock': 500.0 if mode == 'slam-sim' else 250.0,
    }
    for i in range(1, drones + 1):
        d = f'drone{i}'
        expected_hz[f'/{d}/imu'] = 500.0 if mode == 'slam-sim' else 250.0
        expected_hz[f'/{d}/points'] = 10.0 if mode == 'slam-sim' else 5.0
        expected_hz[f'/{d}/kiss/odometry'] = expected_hz[f'/{d}/points']
        if mode == 'slam-sim':
            expected_hz[f'/{d}/ground_truth/odom'] = 50.0
            expected_hz[f'/{d}/cmd_vel'] = 50.0
        else:
            expected_hz[f'/evaluation/drone_{i}/ground_truth'] = 20.0
            expected_hz[f'/drone_{i}/image'] = 2.0
            expected_hz[f'/{d}/fmu/in/offboard_control_mode'] = 20.0
            expected_hz[f'/{d}/fmu/in/trajectory_setpoint'] = 20.0
    if mode == 'full':
        expected_hz['/mission_live/detections'] = 3.0
        expected_hz['/room_mission/status'] = 2.0

    def record(topic: str, stamp_s: float | None):
        now = time.monotonic()
        with lock:
            s = stats[topic]
            s['count'] += 1
            if s['first_wall'] is None:
                s['first_wall'] = now
            s['last_wall'] = now
            if stamp_s is not None and stamp_s > 0.0:
                if s['stamps_s']:
                    dt = stamp_s - s['stamps_s'][-1]
                    if dt > s['max_gap_s']:
                        s['max_gap_s'] = dt
                    exp_hz = expected_hz.get(topic)
                    if exp_hz and dt > 1.5 / exp_hz:
                        missed = max(1, round(dt * exp_hz) - 1)
                        s['gaps_dropped'] += missed
                s['stamps_s'].append(stamp_s)

    def on_clock(msg: Clock):
        ts = msg.clock.sec + msg.clock.nanosec * 1e-9
        with lock:
            clock_stamps.append((time.monotonic(), ts))
        record('/clock', ts)

    node.create_subscription(Clock, '/clock', on_clock, qos_profile_sensor_data)

    for i in range(1, drones + 1):
        d = f'drone{i}'
        node.create_subscription(
            Imu, f'/{d}/imu',
            lambda m, t=f'/{d}/imu': record(t, m.header.stamp.sec + m.header.stamp.nanosec * 1e-9),
            qos_profile_sensor_data,
        )
        node.create_subscription(
            PointCloud2, f'/{d}/points',
            lambda m, t=f'/{d}/points': record(t, m.header.stamp.sec + m.header.stamp.nanosec * 1e-9),
            qos_profile_sensor_data,
        )
        node.create_subscription(
            Odometry, f'/{d}/kiss/odometry',
            lambda m, t=f'/{d}/kiss/odometry': record(t, m.header.stamp.sec + m.header.stamp.nanosec * 1e-9),
            20,
        )
        if mode == 'slam-sim':
            node.create_subscription(
                Odometry, f'/{d}/ground_truth/odom',
                lambda m, t=f'/{d}/ground_truth/odom': record(t, m.header.stamp.sec + m.header.stamp.nanosec * 1e-9),
                qos_profile_sensor_data,
            )
            node.create_subscription(
                Twist, f'/{d}/cmd_vel',
                lambda m, t=f'/{d}/cmd_vel': record(t, None),
                10,
            )
        else:
            node.create_subscription(
                Odometry, f'/evaluation/drone_{i}/ground_truth',
                lambda m, t=f'/evaluation/drone_{i}/ground_truth': record(t, m.header.stamp.sec + m.header.stamp.nanosec * 1e-9),
                qos_profile_sensor_data,
            )
            node.create_subscription(
                Image, f'/drone_{i}/image',
                lambda m, t=f'/drone_{i}/image': record(t, m.header.stamp.sec + m.header.stamp.nanosec * 1e-9),
                qos_profile_sensor_data,
            )
            node.create_subscription(
                OffboardControlMode, f'/{d}/fmu/in/offboard_control_mode',
                lambda m, t=f'/{d}/fmu/in/offboard_control_mode': record(t, m.timestamp * 1e-6),
                qos_profile_sensor_data,
            )
            node.create_subscription(
                TrajectorySetpoint, f'/{d}/fmu/in/trajectory_setpoint',
                lambda m, t=f'/{d}/fmu/in/trajectory_setpoint': record(t, m.timestamp * 1e-6),
                qos_profile_sensor_data,
            )

    if mode == 'full':
        node.create_subscription(
            String, '/mission_live/detections',
            lambda m: record('/mission_live/detections', None),
            10,
        )
        node.create_subscription(
            String, '/room_mission/status',
            lambda m: record('/room_mission/status', None),
            10,
        )

    node.create_subscription(
        Keyframe, '/keyframe_result',
        lambda m: record('/keyframe_result', m.header.stamp.sec + m.header.stamp.nanosec * 1e-9),
        20,
    )
    node.create_subscription(
        PointCloud2, '/octomap_cloud_in',
        lambda m: record('/octomap_cloud_in', m.header.stamp.sec + m.header.stamp.nanosec * 1e-9),
        100,
    )
    latched = QoSProfile(
        history=QoSHistoryPolicy.KEEP_LAST,
        depth=1,
        reliability=QoSReliabilityPolicy.RELIABLE,
        durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
    )
    node.create_subscription(
        PointCloud2, '/octomap_point_cloud_centers',
        lambda m: record('/octomap_point_cloud_centers', m.header.stamp.sec + m.header.stamp.nanosec * 1e-9),
        latched,
    )
    node.create_subscription(
        MarkerArray, '/occupied_cells_vis_array',
        lambda m: record('/occupied_cells_vis_array', None),
        10,
    )
    node.create_subscription(
        PointCloud2, '/map/cloud',
        lambda m: record('/map/cloud', m.header.stamp.sec + m.header.stamp.nanosec * 1e-9),
        10,
    )

    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    print(f'[monitor] Waiting for /clock (up to 30s)...', flush=True)
    wait_start = time.monotonic()
    while time.monotonic() - wait_start < 30.0:
        with lock:
            if len(clock_stamps) >= 5:
                break
        time.sleep(0.2)

    print(f'[monitor] Measuring for {duration_s:.1f}s sim-time...', flush=True)
    measure_start = time.monotonic()
    with lock:
        start_sim = clock_stamps[-1][1] if clock_stamps else 0.0
        # Reset counters so startup transients don't skew the 60s sim window
        stats.clear()
        clock_stamps.clear()

    max_wall_wait = max(duration_s * 10.0, 600.0)
    while True:
        time.sleep(0.25)
        with lock:
            cur_sim_elapsed = (clock_stamps[-1][1] - clock_stamps[0][1]) if len(clock_stamps) >= 2 else 0.0
        if cur_sim_elapsed >= duration_s:
            break
        if time.monotonic() - measure_start >= max_wall_wait:
            print(f'[monitor] Safety wall timeout ({max_wall_wait:.0f}s) reached at sim_elapsed={cur_sim_elapsed:.2f}s.', flush=True)
            break
    measure_end = time.monotonic()
    wall_elapsed = measure_end - measure_start

    with lock:
        sim_elapsed = (clock_stamps[-1][1] - clock_stamps[0][1]) if len(clock_stamps) >= 2 else 0.0
        actual_rtf = sim_elapsed / wall_elapsed if wall_elapsed > 0 else 0.0
        report = {
            'mode': mode,
            'wall_elapsed_s': round(wall_elapsed, 3),
            'sim_elapsed_s': round(sim_elapsed, 3),
            'actual_rtf': round(actual_rtf, 4),
            'topics': {},
        }
        for topic in sorted(set(list(expected_hz.keys()) + list(stats.keys()))):
            s = stats[topic]
            cnt = s['count']
            stamps = s['stamps_s']
            span_sim = (stamps[-1] - stamps[0]) if len(stamps) >= 2 else sim_elapsed
            wall_hz = cnt / wall_elapsed if wall_elapsed > 0 else 0.0
            sim_hz = (len(stamps) - 1) / span_sim if (len(stamps) >= 2 and span_sim > 0) else (cnt / sim_elapsed if sim_elapsed > 0 else 0.0)
            exp_hz = expected_hz.get(topic)
            exp_count = int(round(exp_hz * sim_elapsed)) if (exp_hz and sim_elapsed > 0) else None
            drop_pct = None
            if exp_count and exp_count > 0:
                drop_pct = round(max(0.0, (exp_count - cnt) / exp_count * 100.0), 2)
            report['topics'][topic] = {
                'count': cnt,
                'wall_hz': round(wall_hz, 2),
                'sim_hz': round(sim_hz, 2),
                'expected_sim_hz': exp_hz,
                'expected_count_in_sim_window': exp_count,
                'gap_dropped_msgs': s['gaps_dropped'],
                'count_deficit_pct': drop_pct,
                'max_sim_gap_s': round(s['max_gap_s'], 4),
            }

        # FAST-LIO2 scan-to-odom retention per drone
        report['fastlio_scan_retention'] = {}
        for i in range(1, drones + 1):
            d = f'drone{i}'
            pts = stats[f'/{d}/points']['count']
            odom = stats[f'/{d}/kiss/odometry']['count']
            report['fastlio_scan_retention'][d] = {
                'points_in': pts,
                'odom_out': odom,
                'dropped_scans': max(0, pts - odom),
                'retention_pct': round((odom / pts * 100.0) if pts > 0 else 0.0, 2),
            }

    out_json.write_text(json.dumps(report, indent=2), encoding='utf-8')
    print(json.dumps(report, indent=2), flush=True)
    node.destroy_node()
    rclpy.try_shutdown()


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument('--mode', choices=('slam-sim', 'full'), default='slam-sim')
    parser.add_argument('--duration', type=float, default=60.0)
    parser.add_argument('--drones', type=int, default=3)
    parser.add_argument('--out', type=Path, default=ROOT / 'cpu_benchmark_report.json')
    parser.add_argument('--monitor-only', action='store_true')
    args = parser.parse_args()

    if args.monitor_only:
        _run_monitor(args.duration, args.drones, args.mode, args.out)
        return 0

    os.environ['ROS_DOMAIN_ID'] = '91'
    env = os.environ.copy()
    # Force CPU-only software rendering (llvmpipe) even on a GPU laptop
    for var in ('__NV_PRIME_RENDER_OFFLOAD', '__GLX_VENDOR_LIBRARY_NAME',
                'LIBGL_ALWAYS_SOFTWARE', 'MESA_D3D12_DEFAULT_ADAPTER_NAME'):
        env.pop(var, None)
    env['GALLIUM_DRIVER'] = 'llvmpipe'
    env['MESA_LOADER_DRIVER_OVERRIDE'] = 'llvmpipe'

    procs = []
    try:
        if args.mode == 'slam-sim':
            procs.append(subprocess.Popen(
                ['ros2', 'launch', 'drone_slam_sim', 'multi_sim.launch.py',
                 'gui:=false', 'rviz:=false', 'loops:=0'],
                cwd=str(ROOT), env=env, stdin=subprocess.DEVNULL, start_new_session=True,
            ))
            time.sleep(8.0)
            procs.append(subprocess.Popen(
                ['ros2', 'launch', 'slam_backend', 'multi_slam_stack.launch.py',
                 'auto_install_deps:=false', 'rviz:=false'],
                cwd=str(ROOT), env=env, stdin=subprocess.DEVNULL, start_new_session=True,
            ))
            time.sleep(4.0)
        else:
            procs.append(subprocess.Popen(
                ['python3', 'start.py', '--drones', str(args.drones),
                 '--world', 'world.sdf', '--cpu-mode', '--no-gui', '--skip-setup'],
                cwd=str(ROOT), env=env, stdin=subprocess.DEVNULL, start_new_session=True,
            ))
            time.sleep(15.0)
            procs.append(subprocess.Popen(
                ['python3', 'px4_demo/launch_generated_slam.py',
                 '--world', 'world.sdf', '--drones', str(args.drones)],
                cwd=str(ROOT), env=env, stdin=subprocess.DEVNULL, start_new_session=True,
            ))
            time.sleep(5.0)
            for idx in range(1, args.drones + 1):
                exec_name = 'drone_flight' if idx == 1 else f'drone_flight_{idx}'
                procs.append(subprocess.Popen(
                    ['ros2', 'run', 'drone_flight', exec_name, '--n-drones', str(args.drones)],
                    cwd=str(ROOT), env=env, stdin=subprocess.DEVNULL, start_new_session=True,
                ))
            time.sleep(2.0)
            mission_out = ROOT / 'mission_runs' / 'bench_cpu_60s'
            mission_out.mkdir(parents=True, exist_ok=True)
            procs.append(subprocess.Popen(
                ['python3', 'room_mission_node.py', '--world', 'world.sdf',
                 '--drones', str(args.drones), '--mode', 'explore',
                 '--run-id', 'bench_cpu_60s', '--out', str(mission_out)],
                cwd=str(ROOT), env=env, stdin=subprocess.DEVNULL, start_new_session=True,
            ))
            yolo_py = ROOT / 'mission_planner_handoff' / '.venv-yolo' / 'bin' / 'python'
            procs.append(subprocess.Popen(
                [str(yolo_py), 'mission_target_detector.py', '--drones', str(args.drones)],
                cwd=str(ROOT), env=env, stdin=subprocess.DEVNULL, start_new_session=True,
            ))
            time.sleep(5.0)

        _run_monitor(args.duration, args.drones, args.mode, args.out)
    finally:
        for p in reversed(procs):
            if p.poll() is None:
                try:
                    os.killpg(os.getpgid(p.pid), signal.SIGINT)
                except ProcessLookupError:
                    pass
        time.sleep(3.0)
        for p in reversed(procs):
            if p.poll() is None:
                try:
                    os.killpg(os.getpgid(p.pid), signal.SIGKILL)
                except ProcessLookupError:
                    pass
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
