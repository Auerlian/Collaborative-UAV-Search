"""Start the Gazebo simulation, PX4 SITL fleet, MicroXRCEAgent, and ROS 2 bridges: python3 start.py."""
from __future__ import annotations

import argparse
import os
from pathlib import Path
import shutil
import signal
import socket
import subprocess
import sys
import tempfile
import time
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

import setup_env  # noqa: E402

DRONE_SCALE = 0.6  # Revertable: set to 1.0 when reverting drones/drone_*.sdf to full-size x500
LIDAR_PROFILES = {
    'full': None,
    'light': {'horizontal': 256, 'vertical': 16, 'update_rate': 5, 'camera_rate': 2},
    # For runs that do not use the lidar (the manual baseline): almost no lidar, camera left at its own rate.
    'minimal': {'horizontal': 32, 'vertical': 2, 'update_rate': 1},
}


def configure_gz_env(env: dict[str, str], px4_dir: Path, cpu_mode: bool = False) -> str:
    models_dir = str(px4_dir / 'Tools' / 'simulation' / 'gz' / 'models')
    worlds_dir = str(px4_dir / 'Tools' / 'simulation' / 'gz' / 'worlds')
    plugins_dir = str(px4_dir / 'build' / 'px4_sitl_default' / 'src' / 'modules' / 'simulation' / 'gz_plugins')
    server_config = str(px4_dir / 'src' / 'modules' / 'simulation' / 'gz_bridge' / 'server.config')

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
    return setup_env.configure_gpu_env(env, cpu_mode=cpu_mode)


def get_base_index(model_path: Path) -> int:
    model = ET.parse(model_path).getroot().find('model')
    if model is None or model.get('name') not in ('drone_0', 'drone_1'):
        raise ValueError('The drone SDF must contain a model named drone_0 or drone_1')
    return 1 if model.get('name') == 'drone_1' else 0


def apply_lidar_profile(model: ET.Element, profile: str = 'full') -> ET.Element:
    if profile not in LIDAR_PROFILES:
        raise ValueError(f'unknown lidar profile {profile!r}')
    settings = LIDAR_PROFILES[profile]
    if settings is None:
        return model
    lidar = model.find(".//sensor[@name='lidar_3d']")
    if lidar is not None:
        lidar.find('update_rate').text = str(settings['update_rate'])
        lidar.find('lidar/scan/horizontal/samples').text = str(settings['horizontal'])
        lidar.find('lidar/scan/vertical/samples').text = str(settings['vertical'])
    camera = model.find(".//sensor[@name='rgbcam']")
    if camera is not None and 'camera_rate' in settings:
        camera.find('update_rate').text = str(settings['camera_rate'])
    return model


def ensure_px4_world_elements(world: ET.Element, use_units_gauss: bool = False) -> None:
    """Ensure generated worlds include magnetic_field, PX4 Gazebo systems, and spherical_coordinates."""
    if world.find('magnetic_field') is None:
        field = ET.Element('magnetic_field')
        field.text = '6e-06 2.3e-05 -4.2e-05'
        insertion = next((i for i, child in enumerate(world)
                          if child.tag in ('atmosphere', 'scene', 'plugin')), len(world))
        world.insert(insertion, field)

    gauss_str = 'true' if use_units_gauss else 'false'
    mag_children = {'use_units_gauss': gauss_str}
    if not use_units_gauss:
        mag_children['use_earth_frame_ned'] = 'false'

    for plugin in world.findall("plugin[@name='gz::sim::systems::Magnetometer']"):
        for child in list(plugin):
            plugin.remove(child)
        for tag, text in mag_children.items():
            ET.SubElement(plugin, tag).text = text

    existing_plugins = {p.get('name') for p in world.findall('plugin')}
    required_plugins = [
        ('gz-sim-imu-system', 'gz::sim::systems::Imu', None),
        ('gz-sim-air-pressure-system', 'gz::sim::systems::AirPressure', None),
        ('gz-sim-magnetometer-system', 'gz::sim::systems::Magnetometer', mag_children),
        ('gz-sim-navsat-system', 'gz::sim::systems::NavSat', None),
        ('gz-sim-contact-system', 'gz::sim::systems::Contact', None),
    ]
    insertion = next((i for i, child in enumerate(world)
                      if child.tag not in ('physics', 'plugin')), len(world))
    for filename, name, children in required_plugins:
        if name not in existing_plugins:
            plugin = ET.Element('plugin', {'filename': filename, 'name': name})
            if children:
                for tag, text in children.items():
                    ET.SubElement(plugin, tag).text = text
            world.insert(insertion, plugin)
            insertion += 1
            existing_plugins.add(name)

    if world.find('spherical_coordinates') is None:
        sc = ET.SubElement(world, 'spherical_coordinates')
        ET.SubElement(sc, 'surface_model').text = 'EARTH_WGS84'
        ET.SubElement(sc, 'world_frame_orientation').text = 'ENU'
        ET.SubElement(sc, 'latitude_deg').text = '47.397971057728974'
        ET.SubElement(sc, 'longitude_deg').text = '8.546163739800146'
        ET.SubElement(sc, 'elevation').text = '0'


def make_world(model_path: Path, count: int, base_idx: int = 1, world_override: Path | None = None,
               lidar: str = 'full', use_units_gauss: bool = False,
               target_rtf: float | None = None):
    if world_override is not None:
        world_sdf = Path(world_override).expanduser().resolve()
    else:
        world_sdf = ROOT / 'world.sdf'
        if not world_sdf.is_file():
            world_sdf = ROOT / 'px4_demo' / 'test_room.sdf'
    tree = ET.parse(world_sdf)
    world = tree.getroot().find('world')
    world_name = world.get('name') or 'team_room'
    ensure_px4_world_elements(world, use_units_gauss=use_units_gauss)
    if target_rtf is not None:
        physics = world.find('physics')
        if physics is not None:
            rtf_el = physics.find('real_time_factor')
            if rtf_el is None:
                rtf_el = ET.SubElement(physics, 'real_time_factor')
            rtf_el.text = f'{target_rtf:.2f}'
    model = ET.parse(model_path).getroot().find('model')
    base_name = f'drone_{base_idx}'
    if model is None or model.get('name') != base_name:
        raise ValueError(f'The drone SDF must contain a model named {base_name}')
    template = ET.tostring(apply_lidar_profile(model, lidar), encoding='unicode')

    spawns = {frame.get('name'): frame.findtext('pose') for frame in world.findall('frame')}
    for offset in range(count):
        idx = base_idx + offset
        per_drone_path = model_path.parent / f'drone_{idx}.sdf'
        if per_drone_path.is_file():
            per_model = ET.parse(per_drone_path).getroot().find('model')
            drone = apply_lidar_profile(per_model, lidar)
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


def write_lazy_viz_bridge_yaml(path: Path, extra_image_topics: list[str]) -> None:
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


def bridge_topics(count: int, base_idx: int = 1, world_name: str = 'team_room') -> list[str]:
    topics = ['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock']
    remaps = []
    for offset in range(count):
        idx = base_idx + offset
        ns = f'/drone_{idx}'
        imu_topic = f'/world/{world_name}/model/drone_{idx}/link/base_link/sensor/imu_sensor/imu'
        for topic, ros_type, gz_type, direction in [
            (f'{ns}/gazebo/command/twist', 'geometry_msgs/msg/Twist', 'Twist', ']'),
            (f'{ns}/enable', 'std_msgs/msg/Bool', 'Boolean', ']'),
            (f'{ns}/odom', 'nav_msgs/msg/Odometry', 'Odometry', '['),
            (f'{ns}/scan/points', 'sensor_msgs/msg/PointCloud2', 'PointCloudPacked', '['),
            (imu_topic, 'sensor_msgs/msg/Imu', 'IMU', '['),
            # Fixed rgbcam in drones/drone_N.sdf publishes directly on /drone_N/image & /drone_N/camera_info
            (f'{ns}/image', 'sensor_msgs/msg/Image', 'Image', '['),
            (f'{ns}/camera_info', 'sensor_msgs/msg/CameraInfo', 'CameraInfo', '['),
        ]:
            topics.append(f'{topic}@{ros_type}{direction}gz.msgs.{gz_type}')
        remaps += [
            '-r', f'{ns}/gazebo/command/twist:={ns}/cmd_vel',
            '-r', f'{ns}/odom:=/evaluation/drone_{idx}/ground_truth',
            '-r', f'{ns}/scan/points:=/drone{offset + 1}/points',
            '-r', f'{imu_topic}:=/drone{offset + 1}/imu',
        ]
    return topics + ['--ros-args'] + remaps


def _udp_port_in_use(port: int) -> bool:
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        try:
            sock.bind(('0.0.0.0', port))
            return False
        except OSError:
            return True


def terminate_process(process: subprocess.Popen, sig: int) -> None:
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


def interrupt_on_sigterm(*_):
    raise KeyboardInterrupt


def stop_all(processes: list[subprocess.Popen], grace_s: float = 8.0) -> None:
    for process in reversed(processes):
        terminate_process(process, signal.SIGTERM)
    deadline = time.monotonic() + grace_s
    while time.monotonic() < deadline and any(p.poll() is None for p in processes):
        time.sleep(0.1)
    for process in processes:
        if process.poll() is None:
            terminate_process(process, signal.SIGKILL)
            process.wait()


def autostart_id(px4_dir: Path, drone_type: str) -> str:
    folder = px4_dir / 'ROMFS' / 'px4fmu_common' / 'init.d-posix' / 'airframes'
    matches = sorted(folder.glob(f'*_{drone_type}'))
    if matches:
        prefix = matches[0].name.split('_', 1)[0]
        if prefix.isdigit():
            return prefix
    return '4001'


def main(argv: list[str] | None = None) -> int:
    signal.signal(signal.SIGTERM, interrupt_on_sigterm)
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--drones', type=int, choices=(1, 2, 3), default=1)
    parser.add_argument('--no-gui', action='store_true')
    parser.add_argument('--model', type=Path, default=ROOT / 'drones' / 'drone_1.sdf')
    parser.add_argument('--world', type=Path, default=None,
                        help='Custom world SDF path (default: world.sdf or px4_demo/test_room.sdf)')
    parser.add_argument('--px4-dir', type=Path, default=None,
                        help='Existing PX4-Autopilot checkout (auto-detected or cloned if omitted)')
    parser.add_argument('--render-engine', help='Gazebo render engine, such as ogre2')
    parser.add_argument('--xrce-agent', type=Path, default=None,
                        help='MicroXRCEAgent executable (auto-detected if omitted)')
    parser.add_argument('--no-xrce-agent', action='store_true',
                        help='Use an externally started MicroXRCEAgent instead of managing one here')
    parser.add_argument('--xrce-port', type=int, default=8888)
    parser.add_argument('--drone-type', default='gz_x500',
                        help='PX4 airframe (default gz_x500 for fixed rgbcam on x500_06)')
    parser.add_argument('--lidar', choices=sorted(LIDAR_PROFILES), default='full',
                        help='3D lidar profile: full (512x64 at 10 Hz), light (256x16 at 5 Hz) or minimal '
                             '(32x2 at 1 Hz, for runs without SLAM; kept in CPU mode)')
    parser.add_argument('--rtf', type=float, default=None,
                        help='Target Gazebo real_time_factor (default: 0.20 on CPU-only/cpu-mode, 1.0 on GPU)')
    parser.add_argument('--cpu-mode', action='store_true',
                        help='Force CPU-only software rendering, 0.20x RTF, and mandatory light lidar')
    parser.add_argument('--skip-setup', action='store_true',
                        help='Skip automatic dependency/build verification at startup')
    args = parser.parse_args(argv)

    if not shutil.which('gz') or not shutil.which('ros2'):
        parser.error('Run in Ubuntu with Gazebo installed and ROS 2 Jazzy sourced.')

    if args.skip_setup:
        px4_dir = setup_env.locate_px4_dir(args.px4_dir)
        use_units_gauss = setup_env.px4_magnetometer_use_gauss(px4_dir)
        xrce_agent = None if args.no_xrce_agent else setup_env.resolve_xrce_agent(args.xrce_agent, auto_build=False)
    else:
        info = setup_env.ensure_environment(px4_dir=args.px4_dir, need_px4=True, need_yolo=False, auto_install=True)
        px4_dir = Path(info['px4_dir'])
        use_units_gauss = bool(info['use_units_gauss'])
        xrce_agent = None if args.no_xrce_agent else (
            setup_env.resolve_xrce_agent(args.xrce_agent) if args.xrce_agent else Path(info['xrce_agent'])
        )

    env = os.environ.copy()
    if not env.get('GZ_PARTITION'):
        env['GZ_PARTITION'] = f'robotics_starter_{os.getpid()}'
    cpu_mode = bool(args.cpu_mode or not setup_env.has_usable_gazebo_gpu())
    gpu_desc = configure_gz_env(env, px4_dir, cpu_mode=args.cpu_mode)
    target_rtf = args.rtf if args.rtf is not None else (0.20 if cpu_mode else 1.0)
    lidar_profile = 'light' if cpu_mode and args.lidar != 'minimal' else args.lidar
    if lidar_profile != args.lidar:
        print(f"CPU-only mode: forcing --lidar light (overriding --lidar {args.lidar}).", flush=True)
    print(
        f"Gazebo partition: {env['GZ_PARTITION']} | Graphics: {gpu_desc} | "
        f"Target RTF: {target_rtf:.2f}x | LiDAR: {lidar_profile}",
        flush=True,
    )

    model_path = args.model.expanduser().resolve()
    base_idx = get_base_index(model_path)
    airframe_id = autostart_id(px4_dir, args.drone_type)

    processes: list[subprocess.Popen] = []
    try:
        with tempfile.TemporaryDirectory(prefix='robotics-starter-') as folder:
            world_path = Path(folder) / 'world.sdf'
            world_tree, world_name, extra_image_topics = make_world(
                model_path, args.drones, base_idx, args.world,
                lidar=lidar_profile, use_units_gauss=use_units_gauss,
                target_rtf=target_rtf,
            )
            world_tree.write(world_path, encoding='unicode')

            gz_cmd = ['gz', 'sim', '-r']
            if args.no_gui:
                gz_cmd.append('-s')
                if not env.get('DISPLAY'):
                    gz_cmd.append('--headless-rendering')
            if args.render_engine:
                gz_cmd += ['--render-engine', args.render_engine]
            gz_cmd.append(str(world_path))
            processes.append(subprocess.Popen(gz_cmd, env=env, start_new_session=True))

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

            if xrce_agent and not _udp_port_in_use(args.xrce_port):
                agent = subprocess.Popen(
                    [str(xrce_agent), 'udp4', '-p', str(args.xrce_port)],
                    env=env,
                    stdin=subprocess.DEVNULL,
                    start_new_session=True,
                )
                processes.append(agent)
                time.sleep(0.25)
                if agent.poll() is not None:
                    raise RuntimeError(f'MicroXRCEAgent exited early with code {agent.returncode}')
                print(f'PX4 uXRCE-DDS agent listening on UDP {args.xrce_port}', flush=True)
            elif xrce_agent:
                print(f'UDP {args.xrce_port} already bound; reusing running MicroXRCEAgent.', flush=True)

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

            px4_bin = px4_dir / 'build' / 'px4_sitl_default' / 'bin' / 'px4'
            px4_cwd_candidates = [
                px4_dir / 'build' / 'px4_sitl_default' / 'src' / 'modules' / 'simulation' / 'gz_bridge',
                px4_dir,
            ]
            px4_cwd = next((p for p in px4_cwd_candidates if p.is_dir()), px4_dir)

            for offset in range(args.drones):
                for bson_file in (px4_dir / 'build' / 'px4_sitl_default' / 'rootfs' / str(offset) / 'fs').glob('parameters*.bson'):
                    bson_file.unlink(missing_ok=True)
                idx = base_idx + offset
                px4_env = env.copy()
                px4_env['PX4_SYS_AUTOSTART'] = airframe_id
                px4_env['PX4_SIM_MODEL'] = args.drone_type
                px4_env['PX4_GZ_STANDALONE'] = '1'
                px4_env['PX4_GZ_WORLD'] = world_name
                px4_env['PX4_GZ_MODEL_NAME'] = f'drone_{idx}'
                px4_env['PX4_UXRCE_DDS_NS'] = f'drone{offset + 1}'
                px4_env['PX4_PARAM_UXRCE_DDS_SYNCT'] = '0'
                px4_env['PX4_PARAM_NAV_DLL_ACT'] = '0'
                px4_env['PX4_PARAM_COM_LOW_BAT_ACT'] = '0'
                px4_env['PX4_PARAM_SIM_BAT_MIN_PCT'] = '100.0'
                px4_env['PX4_PARAM_COM_RCL_EXCEPT'] = '4'

                # Keep stdin as an open pipe so PX4 pxh never spins on EOF when launched headless
                px4_proc = subprocess.Popen(
                    [str(px4_bin), '-i', str(offset)],
                    cwd=str(px4_cwd),
                    env=px4_env,
                    stdin=subprocess.PIPE,
                    start_new_session=True,
                )
                processes.append(px4_proc)

            print(f'Started {args.drones} drone(s) with PX4 ({args.drone_type}). Ctrl+C closes the simulation.',
                  flush=True)
            px4_param_bin = px4_dir / 'build' / 'px4_sitl_default' / 'bin' / 'px4-param'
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
                            params_sent[offset] = True
                time.sleep(0.5)
            raise RuntimeError('Gazebo, PX4, or the ROS bridge stopped; check the output above.')
    except KeyboardInterrupt:
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        px4_shutdown_bin = px4_dir / 'build' / 'px4_sitl_default' / 'bin' / 'px4-shutdown'
        if px4_shutdown_bin.is_file():
            for offset in range(args.drones):
                try:
                    subprocess.run(
                        [str(px4_shutdown_bin), '--instance', str(offset)],
                        stdin=subprocess.DEVNULL,
                        stdout=subprocess.DEVNULL,
                        stderr=subprocess.DEVNULL,
                        check=False,
                        timeout=3,
                    )
                except subprocess.TimeoutExpired:
                    pass
        stop_all(processes)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
