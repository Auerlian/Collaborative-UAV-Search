"""Start the shared test room, PX4 SITL, and ROS bridges: python3 start.py."""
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
PX4_DIR = ROOT.parent / 'PX4-Autopilot'
PX4_REPO_URL = 'https://github.com/PX4/PX4-Autopilot.git'


def ensure_px4():
    if not PX4_DIR.is_dir():
        print(f'PX4-Autopilot not found at {PX4_DIR}. Cloning from {PX4_REPO_URL}...', flush=True)
        subprocess.run(
            ['git', 'clone', PX4_REPO_URL, '--recursive', str(PX4_DIR)],
            cwd=str(ROOT.parent),
            check=True,
        )
    plugins_dir = PX4_DIR / 'build' / 'px4_sitl_default' / 'src' / 'modules' / 'simulation' / 'gz_plugins'
    if not plugins_dir.is_dir():
        print('Building PX4 SITL default target before launching Gazebo...', flush=True)
        subprocess.run(['make', 'px4_sitl_default'], cwd=str(PX4_DIR), check=True)


def configure_gz_env(env):
    models_dir = str(PX4_DIR / 'Tools' / 'simulation' / 'gz' / 'models')
    worlds_dir = str(PX4_DIR / 'Tools' / 'simulation' / 'gz' / 'worlds')
    plugins_dir = str(PX4_DIR / 'build' / 'px4_sitl_default' / 'src' / 'modules' / 'simulation' / 'gz_plugins')
    server_config = str(PX4_DIR / 'src' / 'modules' / 'simulation' / 'gz_bridge' / 'server.config')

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


def make_world(model_path, count):
    tree = ET.parse(ROOT / 'world.sdf')
    world = tree.getroot().find('world')
    model = ET.parse(model_path).getroot().find('model')
    if model is None or model.get('name') != 'drone_0':
        raise ValueError('The drone SDF must contain a model named drone_0')
    template = ET.tostring(model, encoding='unicode')
    # Generated worlds name their safe start poses; the fixed room has none and uses the default.
    spawns = {frame.get('name'): frame.findtext('pose') for frame in world.findall('frame')}
    for i in range(count):
        drone = ET.fromstring(template.replace('drone_0', f'drone_{i}'))
        drone.find('pose').text = spawns.get(f'drone_spawn_{i}', f'1.5 {1.5 + i} 0.06 0 0 0')
        world.append(drone)
    return tree


def bridge_topics(count):
    topics = ['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock']
    remaps = []
    for i in range(count):
        ns = f'/drone_{i}'
        cam_prefix = f'/world/team_room/model/drone_{i}/link/camera_link/sensor/camera'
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
            '-r', f'{ns}/odom:=/evaluation/drone_{i}/ground_truth',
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
    parser.add_argument('--drones', type=int, choices=(1, 3), default=1)
    parser.add_argument('--no-gui', action='store_true')
    parser.add_argument('--model', type=Path, default=ROOT / 'drone.sdf')
    parser.add_argument('--render-engine', help='Gazebo render engine, such as ogre (default: Gazebo picks, ogre2)')
    parser.add_argument('--drone-type', default='gz_x500_gimbal')
    args = parser.parse_args()
    if not shutil.which('gz') or not shutil.which('ros2'):
        parser.error('Run in Ubuntu with Gazebo installed and ROS 2 Jazzy sourced.')

    ensure_px4()

    env = os.environ.copy()
    env['GZ_PARTITION'] = f'robotics_starter_{os.getpid()}'
    configure_gz_env(env)
    print(f"Gazebo partition: {env['GZ_PARTITION']}", flush=True)

    processes = []
    try:
        with tempfile.TemporaryDirectory(prefix='robotics-starter-') as folder:
            world_path = Path(folder) / 'world.sdf'
            make_world(args.model.resolve(), args.drones).write(world_path, encoding='unicode')
            processes.append(subprocess.Popen(
                ['gz', 'sim', '-r'] + (['-s'] if args.no_gui else [])
                + (['--render-engine', args.render_engine] if args.render_engine else []) + [str(world_path)], env=env))
            processes.append(subprocess.Popen(
                ['ros2', 'run', 'ros_gz_bridge', 'parameter_bridge'] + bridge_topics(args.drones),
                env=env,
                stdin=subprocess.DEVNULL,
                start_new_session=True,
            ))

            px4_env = env.copy()
            px4_env['PX4_GZ_STANDALONE'] = '1'
            px4_env['PX4_GZ_WORLD'] = 'team_room'
            px4_env['PX4_GZ_MODEL_NAME'] = 'drone_0'
            px4_env['PX4_PARAM_NAV_DLL_ACT'] = '0'

            px4_proc = subprocess.Popen(
                ['make', 'px4_sitl', args.drone_type],
                cwd=str(PX4_DIR),
                env=px4_env,
            )
            processes.append(px4_proc)

            print(f'Started {args.drones} drone(s) with PX4 ({args.drone_type}). Ctrl+C closes the simulation.', flush=True)
            px4_param_bin = PX4_DIR / 'build' / 'px4_sitl_default' / 'bin' / 'px4-param'
            nav_dll_sent = False
            start_time = time.monotonic()
            while all(p.poll() is None for p in processes):
                if not nav_dll_sent and time.monotonic() - start_time >= 5.0 and px4_param_bin.is_file():
                    subprocess.run(
                        [str(px4_param_bin), '--instance', '0', 'set', 'NAV_DLL_ACT', '0'],
                        stdin=subprocess.DEVNULL,
                        check=False,
                    )
                    nav_dll_sent = True
                time.sleep(0.5)
            raise RuntimeError('Gazebo, PX4, or the ROS bridge stopped; check the output above.')
    except KeyboardInterrupt:
        pass
    finally:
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
