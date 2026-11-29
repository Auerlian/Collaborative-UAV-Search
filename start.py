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
DRONE_SCALE = 0.6  # Revertable: set to 1.0 when reverting drones/drone_*.sdf to full-size x500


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

    local_models_dir = str(ROOT / 'models')
    existing_res = env.get('GZ_SIM_RESOURCE_PATH', '')
    env['GZ_SIM_RESOURCE_PATH'] = ':'.join(
        p for p in [existing_res, local_models_dir, models_dir, worlds_dir] if p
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


def ensure_px4_world_elements(world):
    """Ensure generated worlds include the Gazebo plugins and spherical coordinates PX4 SITL needs."""
    existing_plugins = {p.get('name') for p in world.findall('plugin')}
    required_plugins = [
        ('gz-sim-imu-system', 'gz::sim::systems::Imu', None),
        ('gz-sim-air-pressure-system', 'gz::sim::systems::AirPressure', None),
        (
            'gz-sim-magnetometer-system',
            'gz::sim::systems::Magnetometer',
            {'use_units_gauss': 'false', 'use_earth_frame_ned': 'false'},
        ),
        ('gz-sim-navsat-system', 'gz::sim::systems::NavSat', None),
        ('gz-sim-contact-system', 'gz::sim::systems::Contact', None),
    ]
    for filename, name, children in required_plugins:
        if name not in existing_plugins:
            plugin = ET.SubElement(world, 'plugin', filename=filename, name=name)
            if children:
                for tag, text in children.items():
                    ET.SubElement(plugin, tag).text = text

    if world.find('spherical_coordinates') is None:
        sc = ET.SubElement(world, 'spherical_coordinates')
        ET.SubElement(sc, 'surface_model').text = 'EARTH_WGS84'
        ET.SubElement(sc, 'world_frame_orientation').text = 'ENU'
        ET.SubElement(sc, 'latitude_deg').text = '47.397971057728974'
        ET.SubElement(sc, 'longitude_deg').text = '8.546163739800146'
        ET.SubElement(sc, 'elevation').text = '0'


def make_world(model_path, count, base_idx=0, world_override=None):
    if world_override is not None:
        world_sdf = Path(world_override).resolve()
    else:
        world_sdf = ROOT / 'world.sdf'
        if not world_sdf.is_file():
            world_sdf = ROOT / 'px4_demo' / 'test_room.sdf'
    tree = ET.parse(world_sdf)
    world = tree.getroot().find('world')
    world_name = world.get('name') or 'team_room'
    ensure_px4_world_elements(world)
    model = ET.parse(model_path).getroot().find('model')
    base_name = f'drone_{base_idx}'
    if model is None or model.get('name') != base_name:
        raise ValueError(f'The drone SDF must contain a model named {base_name}')
    template = ET.tostring(model, encoding='unicode')
    # Generated worlds name their safe start poses; the fixed room has none and uses the default.
    spawns = {frame.get('name'): frame.findtext('pose') for frame in world.findall('frame')}
    for offset in range(count):
        idx = base_idx + offset
        per_drone_path = model_path.parent / f'drone_{idx}.sdf'
        if per_drone_path.is_file():
            drone = ET.parse(per_drone_path).getroot().find('model')
        else:
            drone_xml = template.replace(base_name, f'drone_{idx}')
            drone_xml = drone_xml.replace('drone1/lidar_link', f'drone{offset + 1}/lidar_link')
            drone = ET.fromstring(drone_xml)
        drone.find('pose').text = spawns.get(f'drone_spawn_{offset}', f'1.5 {2.0 + offset * 1.5} 0.06 0 0 0')
        world.append(drone)
    extra_image_topics = []
    for m in world.findall('model'):
        if (m.get('name') or '').startswith('viz_cam_'):
            for sensor in m.findall('.//sensor'):
                if sensor.get('type') == 'camera':
                    t_txt = (sensor.findtext('topic') or '').strip()
                    if t_txt:
                        extra_image_topics.append(t_txt)
    return tree, world_name, extra_image_topics


def write_lazy_viz_bridge_yaml(path: Path, extra_image_topics):
    """Write a ros_gz_bridge YAML with lazy: true so room cameras only render when subscribed."""
    lines = []
    for img_topic in extra_image_topics:
        lines.extend([
            f'- topic_name: "{img_topic}"',
            '  ros_type_name: "sensor_msgs/msg/Image"',
            '  gz_type_name: "gz.msgs.Image"',
            '  direction: "GZ_TO_ROS"',
            '  lazy: true',
        ])
    path.write_text('\n'.join(lines) + '\n', encoding='utf-8')


def bridge_topics(count, base_idx=0, world_name='team_room'):
    topics = ['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock']
    remaps = []
    for offset in range(count):
        idx = base_idx + offset
        ns = f'/drone_{idx}'
        cam_prefix = f'/world/{world_name}/model/drone_{idx}/link/camera_link/sensor/camera'
        imu_topic = f'/world/{world_name}/model/drone_{idx}/link/base_link/sensor/imu_sensor/imu'
        for topic, ros_type, gz_type, direction in [
            (f'{ns}/gazebo/command/twist', 'geometry_msgs/msg/Twist', 'Twist', ']'),
            (f'{ns}/enable', 'std_msgs/msg/Bool', 'Boolean', ']'),
            (f'{ns}/odom', 'nav_msgs/msg/Odometry', 'Odometry', '['),
            (f'{ns}/scan', 'sensor_msgs/msg/LaserScan', 'LaserScan', '['),
            (f'{ns}/scan/points', 'sensor_msgs/msg/PointCloud2', 'PointCloudPacked', '['),
            (imu_topic, 'sensor_msgs/msg/Imu', 'IMU', '['),
            (f'{cam_prefix}/image', 'sensor_msgs/msg/Image', 'Image', '['),
            (f'{cam_prefix}/camera_info', 'sensor_msgs/msg/CameraInfo', 'CameraInfo', '['),
        ]:
            topics.append(f'{topic}@{ros_type}{direction}gz.msgs.{gz_type}')
        remaps += [
            '-r', f'{ns}/gazebo/command/twist:={ns}/cmd_vel',
            '-r', f'{ns}/odom:=/evaluation/drone_{idx}/ground_truth',
            '-r', f'{ns}/scan/points:=/drone{offset + 1}/points',
            '-r', f'{imu_topic}:=/drone{offset + 1}/imu',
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
    parser.add_argument('--drones', type=int, choices=(1, 2, 3), default=1)
    parser.add_argument('--no-gui', action='store_true')
    parser.add_argument('--model', type=Path, default=ROOT / 'drones' / 'drone_1.sdf')
    parser.add_argument('--world', type=Path, default=None, help='Custom world SDF path (default: world.sdf or px4_demo/test_room.sdf)')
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

    model_path = args.model.resolve()
    base_idx = get_base_index(model_path)

    processes = []
    try:
        with tempfile.TemporaryDirectory(prefix='robotics-starter-') as folder:
            world_path = Path(folder) / 'world.sdf'
            world_tree, world_name, extra_image_topics = make_world(model_path, args.drones, base_idx, args.world)
            world_tree.write(world_path, encoding='unicode')
            gz_cmd = ['gz', 'sim', '-r']
            if args.no_gui:
                gz_cmd.append('-s')
                if not env.get('DISPLAY'):
                    gz_cmd.append('--headless-rendering')
            if args.render_engine:
                gz_cmd += ['--render-engine', args.render_engine]
            gz_cmd.append(str(world_path))
            processes.append(subprocess.Popen(gz_cmd, env=env))
            processes.append(subprocess.Popen(
                ['ros2', 'run', 'ros_gz_bridge', 'parameter_bridge']
                + bridge_topics(args.drones, base_idx, world_name),
                env=env,
                stdin=subprocess.DEVNULL,
                start_new_session=True,
            ))
            if extra_image_topics:
                viz_bridge_yaml = Path(folder) / 'viz_bridge.yaml'
                write_lazy_viz_bridge_yaml(viz_bridge_yaml, extra_image_topics)
                processes.append(subprocess.Popen(
                    [
                        'ros2', 'run', 'ros_gz_bridge', 'parameter_bridge',
                        '--ros-args',
                        '-r', '__node:=viz_cam_bridge',
                        '-p', f'config_file:={viz_bridge_yaml}',
                        '-p', 'subscription_heartbeat:=250',
                    ],
                    env=env,
                    stdin=subprocess.DEVNULL,
                    start_new_session=True,
                ))
            for offset in range(args.drones):
                processes.append(subprocess.Popen(
                    [
                        'ros2', 'run', 'tf2_ros', 'static_transform_publisher',
                        '--z', f'{0.18 * DRONE_SCALE:.4f}',
                        '--frame-id', f'drone{offset + 1}/base_link',
                        '--child-frame-id', f'drone{offset + 1}/lidar_link',
                        '--ros-args', '-p', 'use_sim_time:=true',
                    ],
                    env=env,
                    stdin=subprocess.DEVNULL,
                    start_new_session=True,
                ))

            px4_bin = PX4_DIR / 'build' / 'px4_sitl_default' / 'bin' / 'px4'
            px4_cwd = PX4_DIR / 'build' / 'px4_sitl_default' / 'src' / 'modules' / 'simulation' / 'gz_bridge'
            for offset in range(args.drones):
                idx = base_idx + offset
                px4_env = env.copy()
                px4_env['PX4_SIM_MODEL'] = args.drone_type
                px4_env['PX4_GZ_STANDALONE'] = '1'
                px4_env['PX4_GZ_WORLD'] = world_name
                px4_env['PX4_GZ_MODEL_NAME'] = f'drone_{idx}'
                px4_env['PX4_UXRCE_DDS_NS'] = f'drone{offset + 1}'
                px4_env['PX4_PARAM_NAV_DLL_ACT'] = '0'
                px4_env['PX4_PARAM_COM_LOW_BAT_ACT'] = '0'
                px4_env['PX4_PARAM_SIM_BAT_MIN_PCT'] = '100.0'
                px4_env['PX4_PARAM_COM_RCL_EXCEPT'] = '4'

                px4_proc = subprocess.Popen(
                    [str(px4_bin), '-i', str(offset), '-d'],
                    cwd=str(px4_cwd),
                    env=px4_env,
                    stdin=subprocess.DEVNULL,
                    start_new_session=True,
                )
                processes.append(px4_proc)

            print(f'Started {args.drones} drone(s) with PX4 ({args.drone_type}). Ctrl+C closes the simulation.', flush=True)
            px4_param_bin = PX4_DIR / 'build' / 'px4_sitl_default' / 'bin' / 'px4-param'
            params_sent = [False] * args.drones
            start_time = time.monotonic()
            while all(p.poll() is None for p in processes):
                if not all(params_sent) and time.monotonic() - start_time >= 5.0 and px4_param_bin.is_file():
                    for offset in range(args.drones):
                        if params_sent[offset]:
                            continue
                        results = [
                            subprocess.run(
                                [str(px4_param_bin), '--instance', str(offset), 'set', param_name, param_value],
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
                                f'Applied PX4 params (instance {offset} / drone{offset + 1}): '
                                'NAV_DLL_ACT=0, COM_LOW_BAT_ACT=0, SIM_BAT_MIN_PCT=100.0, COM_RCL_EXCEPT=4',
                                flush=True,
                            )
                            params_sent[offset] = True
                time.sleep(0.5)
            raise RuntimeError('Gazebo, PX4, or the ROS bridge stopped; check the output above.')
    except KeyboardInterrupt:
        pass
    finally:
        px4_shutdown_bin = PX4_DIR / 'build' / 'px4_sitl_default' / 'bin' / 'px4-shutdown'
        if px4_shutdown_bin.is_file():
            for offset in range(args.drones):
                subprocess.run(
                    [str(px4_shutdown_bin), '--instance', str(offset)],
                    stdin=subprocess.DEVNULL,
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.DEVNULL,
                    check=False,
                    timeout=3,
                )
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
