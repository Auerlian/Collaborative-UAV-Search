"""Start one or three PX4 software-in-the-loop models and their sensor bridges."""
import argparse
import os
from pathlib import Path
import shutil
import signal
import subprocess
import tempfile
import time
import xml.etree.ElementTree as ET


ROOT = Path(__file__).resolve().parent
DEFAULT_PX4_DIR = ROOT.parent.parent / 'PX4-Autopilot'


def ensure_px4(px4_dir):
    plugins_dir = px4_dir / 'build' / 'px4_sitl_default' / 'src' / 'modules' / 'simulation' / 'gz_plugins'
    if not plugins_dir.is_dir():
        print('Building PX4 SITL default target before launching Gazebo...', flush=True)
        subprocess.run(['make', 'px4_sitl_default'], cwd=px4_dir, check=True)


def configure_gz_env(env, px4_dir):
    models_dir = str(px4_dir / 'Tools' / 'simulation' / 'gz' / 'models')
    worlds_dir = str(px4_dir / 'Tools' / 'simulation' / 'gz' / 'worlds')
    plugins_dir = str(px4_dir / 'build' / 'px4_sitl_default' / 'src' / 'modules' / 'simulation' / 'gz_plugins')
    server_config = str(px4_dir / 'src' / 'modules' / 'simulation' / 'gz_bridge' / 'server.config')

    env['PX4_GZ_MODELS'] = models_dir
    env['PX4_GZ_WORLDS'] = worlds_dir
    env['PX4_GZ_PLUGINS'] = plugins_dir
    env['PX4_GZ_SERVER_CONFIG'] = server_config

    existing_res = env.get('GZ_SIM_RESOURCE_PATH', '')
    env['GZ_SIM_RESOURCE_PATH'] = ':'.join(
        p for p in [existing_res, models_dir, worlds_dir] if p
    )
    existing_plug = env.get('GZ_SIM_SYSTEM_PLUGIN_PATH', '')
    env['GZ_SIM_SYSTEM_PLUGIN_PATH'] = ':'.join(
        p for p in [existing_plug, plugins_dir] if p
    )
    env['GZ_SIM_SERVER_CONFIG_PATH'] = server_config
    env['GZ_IP'] = '127.0.0.1'


def get_base_index(model_path):
    model = ET.parse(model_path).getroot().find('model')
    if model is None or model.get('name') not in ('drone_0', 'drone_1'):
        raise ValueError('The drone SDF must contain a model named drone_0 or drone_1')
    return 1 if model.get('name') == 'drone_1' else 0


def make_world(model_path, count, base_idx=0):
    tree = ET.parse(ROOT / 'test_room.sdf')
    world = tree.getroot().find('world')
    model = ET.parse(model_path).getroot().find('model')
    base_name = f'drone_{base_idx}'
    if model is None or model.get('name') != base_name:
        raise ValueError(f'The drone SDF must contain a model named {base_name}')
    template = ET.tostring(model, encoding='unicode')
    # Generated worlds name their safe start poses; the fixed room has none and uses the default.
    spawns = {frame.get('name'): frame.findtext('pose') for frame in world.findall('frame')}
    for offset in range(count):
        idx = base_idx + offset
        drone_xml = template.replace(base_name, f'drone_{idx}')
        drone_xml = drone_xml.replace('drone1/lidar_link', f'drone{offset + 1}/lidar_link')
        drone = ET.fromstring(drone_xml)
        spawn = spawns.get(f'drone_spawn_{offset}')
        if spawn is None:
            if source_world is not None:
                raise ValueError(f'World is missing drone_spawn_{offset}')
            spawn = f'1.5 {2.0 + offset} 0.06 0 0 0'
        drone.find('pose').text = spawn
        world.append(drone)
    return tree


def bridge_topics(count, base_idx=0, world_name='team_room'):
    topics = ['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock']
    remaps = []
    for offset in range(count):
        idx = base_idx + offset
        ns = f'/drone_{idx}'
        cam_prefix = f'/world/{world_name}/model/drone_{idx}/link/camera_link/sensor/camera'
        for topic, ros_type, gz_type, direction in [
            (f'{ns}/gazebo/command/twist', 'geometry_msgs/msg/Twist', 'Twist', ']'),
            (f'{ns}/enable', 'std_msgs/msg/Bool', 'Boolean', ']'),
            (f'{ns}/odom', 'nav_msgs/msg/Odometry', 'Odometry', '['),
            (f'{ns}/scan', 'sensor_msgs/msg/LaserScan', 'LaserScan', '['),
            (f'{ns}/scan/points', 'sensor_msgs/msg/PointCloud2', 'PointCloudPacked', '['),
            (f'{cam_prefix}/image', 'sensor_msgs/msg/Image', 'Image', '['),
            (f'{cam_prefix}/camera_info', 'sensor_msgs/msg/CameraInfo', 'CameraInfo', '['),
        ]:
            topics.append(f'{topic}@{ros_type}{direction}gz.msgs.{gz_type}')
        remaps += [
            '-r', f'{ns}/gazebo/command/twist:={ns}/cmd_vel',
            '-r', f'{ns}/odom:=/evaluation/drone_{idx}/ground_truth',
            '-r', f'{ns}/scan/points:=/drone{offset + 1}/points',
            '-r', f'{cam_prefix}/image:={ns}/image',
            '-r', f'{cam_prefix}/camera_info:={ns}/camera_info',
        ]
    return topics + ['--ros-args'] + remaps


def terminate_process(process, sig):
    if process.poll() is not None:
        return
    try:
        pgid = os.getpgid(process.pid)
        if pgid != os.getpgrp():
            os.killpg(pgid, sig)
        else:
            process.send_signal(sig)
    except ProcessLookupError:
        pass


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--drones', type=int, choices=(1, 3), default=1, help='run one or three PX4 instances')
    parser.add_argument('--no-gui', action='store_true')
    parser.add_argument('--model', type=Path, default=ROOT / 'drone.sdf')
    parser.add_argument('--world', type=Path, default=ROOT / 'test_room.sdf',
                        help='SDF world to launch; for generated worlds it must declare drone_spawn_0..N')
    parser.add_argument('--px4-dir', type=Path, default=DEFAULT_PX4_DIR,
                        help='existing PX4-Autopilot checkout matching the workspace px4_msgs')
    parser.add_argument('--render-engine', help='Gazebo render engine, such as ogre (default: Gazebo picks, ogre2)')
    parser.add_argument('--drone-type', default='gz_x500_gimbal')
    args = parser.parse_args()
    if not shutil.which('gz') or not shutil.which('ros2'):
        parser.error('Run in Ubuntu with Gazebo installed and ROS 2 Jazzy sourced.')

    px4_dir = args.px4_dir.expanduser().resolve()
    if not (px4_dir / 'Tools' / 'simulation' / 'gz').is_dir():
        parser.error(f'PX4 Gazebo sources are missing from {px4_dir}. Set --px4-dir to a compatible checkout.')
    ensure_px4(px4_dir)

    env = os.environ.copy()
    env['GZ_PARTITION'] = f'robotics_starter_{os.getpid()}'
    configure_gz_env(env, px4_dir)
    print(f"Gazebo partition: {env['GZ_PARTITION']}", flush=True)

    model_path = args.model.resolve()
    source_world = args.world.expanduser().resolve()
    if not source_world.is_file():
        parser.error(f'Gazebo world does not exist: {source_world}')
    world_root = ET.parse(source_world).getroot().find('world')
    if world_root is None or not world_root.get('name'):
        parser.error(f'Invalid SDF world: {source_world}')
    selected_world = world_root.get('name')
    base_idx = get_base_index(model_path)

    processes = []
    try:
        with tempfile.TemporaryDirectory(prefix='robotics-starter-') as folder:
            launched_world = Path(folder) / 'world.sdf'
            make_world(model_path, args.drones, base_idx, source_world).write(launched_world, encoding='unicode')
            processes.append(subprocess.Popen(
                ['gz', 'sim', '-r'] + (['-s'] if args.no_gui else [])
                + (['--render-engine', args.render_engine] if args.render_engine else []) + [str(launched_world)], env=env))
            processes.append(subprocess.Popen(
                ['ros2', 'run', 'ros_gz_bridge', 'parameter_bridge']
                + bridge_topics(args.drones, base_idx, selected_world),
                env=env,
                stdin=subprocess.DEVNULL,
                start_new_session=True,
            ))
            for offset in range(args.drones):
                processes.append(subprocess.Popen(
                    [
                        'ros2', 'run', 'tf2_ros', 'static_transform_publisher',
                        '--z', '0.18',
                        '--frame-id', f'drone{offset + 1}/base_link',
                        '--child-frame-id', f'drone{offset + 1}/lidar_link',
                        '--ros-args', '-p', 'use_sim_time:=true',
                    ],
                    env=env,
                    stdin=subprocess.DEVNULL,
                    start_new_session=True,
                ))

            px4_env = env.copy()
            px4_env['PX4_GZ_STANDALONE'] = '1'
            px4_env['PX4_GZ_WORLD'] = 'team_room'
            px4_env['PX4_GZ_MODEL_NAME'] = f'drone_{base_idx}'
            px4_env['PX4_PARAM_NAV_DLL_ACT'] = '0'
            px4_env['PX4_PARAM_COM_LOW_BAT_ACT'] = '0'
            px4_env['PX4_PARAM_SIM_BAT_MIN_PCT'] = '100.0'
            px4_env['PX4_PARAM_COM_RCL_EXCEPT'] = '4'

            px4_proc = subprocess.Popen(
                ['make', 'px4_sitl', args.drone_type],
                cwd=px4_dir,
                env=px4_env,
            )
            processes.append(px4_proc)

            print(f'Started {args.drones} drone(s) with PX4 ({args.drone_type}). Ctrl+C closes the simulation.', flush=True)
            px4_param_bin = px4_dir / 'build' / 'px4_sitl_default' / 'bin' / 'px4-param'
            params_sent = False
            start_time = time.monotonic()
            while all(p.poll() is None for p in processes):
                if not params_sent and time.monotonic() - start_time >= 5.0 and px4_param_bin.is_file():
                    results = [
                        subprocess.run(
                            [str(px4_param_bin), '--instance', '0', 'set', param_name, param_value],
                            stdin=subprocess.DEVNULL,
                            stdout=subprocess.DEVNULL,
                            stderr=subprocess.DEVNULL,
                            check=False,
                        )
                        for param_name, param_value in (
                            ('NAV_DLL_ACT', '0'),
                            ('COM_LOW_BAT_ACT', '0'),
                            ('SIM_BAT_MIN_PCT', '100.0'),
                            ('COM_RCL_EXCEPT', '4'),
                        )
                    ]
                    if all(r.returncode == 0 for r in results):
                        print(
                            'Applied PX4 params: NAV_DLL_ACT=0, COM_LOW_BAT_ACT=0, '
                            'SIM_BAT_MIN_PCT=100.0, COM_RCL_EXCEPT=4',
                            flush=True,
                        )
                        params_sent = True
                time.sleep(0.5)
            raise RuntimeError('Gazebo, PX4, or the ROS bridge stopped; check the output above.')
    except KeyboardInterrupt:
        pass
    finally:
        px4_shutdown_bin = px4_dir / 'build' / 'px4_sitl_default' / 'bin' / 'px4-shutdown'
        if px4_shutdown_bin.is_file():
            try:
                subprocess.run(
                    [str(px4_shutdown_bin), '--instance', '0'],
                    stdin=subprocess.DEVNULL,
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.DEVNULL,
                    check=False,
                    timeout=3,
                )
            except subprocess.TimeoutExpired:
                print('PX4 shutdown timed out. Stopping the demo processes.', flush=True)
        for process in reversed(processes):
            terminate_process(process, signal.SIGTERM)
        for process in processes:
            try:
                process.wait(timeout=8)
            except subprocess.TimeoutExpired:
                terminate_process(process, signal.SIGKILL)
                process.wait()


if __name__ == '__main__':
    main()
