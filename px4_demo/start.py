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


def ensure_px4_world_systems(world):
    """Add the Gazebo systems and world coordinates needed by PX4 sensors/EKF."""
    # Match PX4's standard Gazebo world (d6f12ad). PX4's Gazebo bridge
    # passes magnetometer values through as gauss, so request gauss from the
    # Gazebo system plugin as well as providing the world field.
    if world.find('magnetic_field') is None:
        field = ET.Element('magnetic_field')
        field.text = '6e-06 2.3e-05 -4.2e-05'
        insertion = next((i for i, child in enumerate(world)
                          if child.tag in ('atmosphere', 'scene', 'plugin')), len(world))
        world.insert(insertion, field)

    plugins = (
        ('gz-sim-imu-system', 'gz::sim::systems::Imu', ()),
        ('gz-sim-air-pressure-system', 'gz::sim::systems::AirPressure', ()),
        ('gz-sim-magnetometer-system', 'gz::sim::systems::Magnetometer',
         (('use_units_gauss', 'true'),)),
        ('gz-sim-navsat-system', 'gz::sim::systems::NavSat', ()),
        ('gz-sim-contact-system', 'gz::sim::systems::Contact', ()),
    )
    existing = {plugin.get('name') for plugin in world.findall('plugin')}
    # A world may already declare the magnetometer system. px4_demo/test_room.sdf did, with
    # use_units_gauss=false and use_earth_frame_ned=false: Gazebo then published tesla (|B| ~ 0.0001,
    # "Preflight Fail: Strong magnetic interference") and, once in gauss, an inverted vertical axis
    # (inclination -63.2 deg vs the +63.2 deg reference, "heading estimate not stable"). Make an existing
    # plugin match the one inserted below, which passes PX4's preflight checks in generated worlds.
    for plugin in world.findall("plugin[@name='gz::sim::systems::Magnetometer']"):
        for child in list(plugin):
            plugin.remove(child)
        ET.SubElement(plugin, 'use_units_gauss').text = 'true'
    insertion = next((i for i, child in enumerate(world)
                      if child.tag not in ('physics', 'plugin')), len(world))
    for filename, name, children in plugins:
        if name in existing:
            continue
        plugin = ET.Element('plugin', {'filename': filename, 'name': name})
        for child_name, value in children:
            ET.SubElement(plugin, child_name).text = value
        world.insert(insertion, plugin)
        insertion += 1
        existing.add(name)

    if world.find('spherical_coordinates') is None:
        coordinates = ET.Element('spherical_coordinates')
        ET.SubElement(coordinates, 'surface_model').text = 'EARTH_WGS84'
        ET.SubElement(coordinates, 'world_frame_orientation').text = 'ENU'
        ET.SubElement(coordinates, 'latitude_deg').text = '47.397971057728974'
        ET.SubElement(coordinates, 'longitude_deg').text = '8.546163739800146'
        ET.SubElement(coordinates, 'elevation').text = '0'
        insertion = next((i for i, child in enumerate(world) if child.tag == 'scene'), len(world))
        world.insert(insertion, coordinates)


# Lidar profiles for the PX4 drone's 3D lidar. `full` is drone.sdf as validated (512x64 at 10 Hz). On a
# machine without a GPU (e.g. the lab VM) Gazebo renders `full` at only 0.5-1.2 Hz, so SLAM poses go stale
# and drone_flight rejects every goal; `light` (256x16 at 5 Hz, same field of view and range) renders at
# ~4 Hz there, which keeps the SLAM pose inside drone_flight's unchanged 0.5 s freshness limit.
# `light` also renders the room-search camera at 2 Hz instead of 5: with three drones on the lab VM the
# cameras roughly halved the lidar/SLAM rates, and the mission only needs a recent frame at each viewpoint.
LIDAR_PROFILES = {'full': None, 'light': {'horizontal': 256, 'vertical': 16, 'update_rate': 5, 'camera_rate': 2}}


def apply_lidar_profile(model, profile='full'):
    """Set the 3D lidar's resolution and rate on a drone <model> element for the chosen profile."""
    if profile not in LIDAR_PROFILES:
        raise ValueError(f'unknown lidar profile {profile!r}')
    settings = LIDAR_PROFILES[profile]
    if settings is None:
        return model
    lidar = model.find(".//sensor[@name='lidar_3d']")
    if lidar is None:
        raise ValueError('The drone SDF has no lidar_3d sensor')
    lidar.find('update_rate').text = str(settings['update_rate'])
    lidar.find('lidar/scan/horizontal/samples').text = str(settings['horizontal'])
    lidar.find('lidar/scan/vertical/samples').text = str(settings['vertical'])
    camera = model.find(".//sensor[@name='rgbcam']")
    if camera is not None and 'camera_rate' in settings:
        camera.find('update_rate').text = str(settings['camera_rate'])
    return model


def spawn_source(world_path: Path) -> Path | None:
    """The fixed test room declares no drone_spawn frames and uses the default start poses (None);
    any other world, such as a generated one, must declare drone_spawn_0..N."""
    return None if world_path.resolve() == (ROOT / 'test_room.sdf').resolve() else world_path


def make_world(model_path, count, base_idx=0, source_world=None, lidar='full'):
    """Insert PX4 models at a world's declared spawn frames."""
    tree = ET.parse(source_world or ROOT / 'test_room.sdf')
    world = tree.getroot().find('world')
    model = ET.parse(model_path).getroot().find('model')
    base_name = f'drone_{base_idx}'
    if model is None or model.get('name') != base_name:
        raise ValueError(f'The drone SDF must contain a model named {base_name}')
    template = ET.tostring(apply_lidar_profile(model, lidar), encoding='unicode')
    # Generated worlds name their safe start poses; the fixed room has none and uses the default.
    spawns = {frame.get('name'): frame.findtext('pose') for frame in world.findall('frame')}
    for offset in range(count):
        idx = base_idx + offset
        drone_xml = template.replace(base_name, f'drone_{idx}')
        drone_xml = drone_xml.replace('drone1/lidar_link', f'drone{offset + 1}/lidar_link')
        drone_xml = drone_xml.replace('drone1/range_link', f'drone{offset + 1}/range_link')
        drone = ET.fromstring(drone_xml)
        spawn = spawns.get(f'drone_spawn_{offset}')
        if spawn is None:
            if source_world is not None:
                raise ValueError(f'World is missing drone_spawn_{offset}')
            spawn = f'1.5 {2.0 + offset} 0.06 0 0 0'
        drone.find('pose').text = spawn
        world.append(drone)
    ensure_px4_world_systems(world)
    return tree


def bridge_topics(count, base_idx=0, world_name='team_room'):
    topics = ['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock']
    remaps = []
    for offset in range(count):
        idx = base_idx + offset
        ns = f'/drone_{idx}'
        for topic, ros_type, gz_type, direction in [
            (f'{ns}/gazebo/command/twist', 'geometry_msgs/msg/Twist', 'Twist', ']'),
            (f'{ns}/enable', 'std_msgs/msg/Bool', 'Boolean', ']'),
            (f'{ns}/odom', 'nav_msgs/msg/Odometry', 'Odometry', '['),
            (f'{ns}/scan', 'sensor_msgs/msg/LaserScan', 'LaserScan', '['),
            (f'{ns}/range', 'sensor_msgs/msg/LaserScan', 'LaserScan', '['),   # downward rangefinder
            (f'{ns}/scan/points', 'sensor_msgs/msg/PointCloud2', 'PointCloudPacked', '['),
            # The fixed rgbcam (drone.sdf) publishes directly on /drone_N/image and /drone_N/camera_info.
            (f'{ns}/image', 'sensor_msgs/msg/Image', 'Image', '['),
            (f'{ns}/camera_info', 'sensor_msgs/msg/CameraInfo', 'CameraInfo', '['),
        ]:
            topics.append(f'{topic}@{ros_type}{direction}gz.msgs.{gz_type}')
        remaps += [
            '-r', f'{ns}/gazebo/command/twist:={ns}/cmd_vel',
            '-r', f'{ns}/odom:=/evaluation/drone_{idx}/ground_truth',
            '-r', f'{ns}/scan/points:=/drone{offset + 1}/points',
        ]
    return topics + ['--ros-args'] + remaps


def autostart_id(px4_dir, drone_type):
    """Resolve PX4's airframe ID for additional SITL instances."""
    folder = px4_dir / 'ROMFS' / 'px4fmu_common' / 'init.d-posix' / 'airframes'
    matches = sorted(folder.glob(f'*_{drone_type}'))
    if len(matches) != 1:
        raise ValueError(f'Expected one PX4 airframe file for {drone_type!r}, found {len(matches)} in {folder}')
    prefix = matches[0].name.split('_', 1)[0]
    if not prefix.isdigit():
        raise ValueError(f'PX4 airframe file has no numeric autostart ID: {matches[0]}')
    return prefix


def resolve_xrce_agent(explicit=None):
    """Find the Micro XRCE-DDS Agent executable used by PX4 uXRCE clients."""
    if explicit:
        path = Path(explicit).expanduser().resolve()
        if path.is_file() and os.access(path, os.X_OK):
            return path
        raise ValueError(f'MicroXRCEAgent is not executable: {Path(explicit).expanduser()}')
    candidates = []
    located = shutil.which('MicroXRCEAgent')
    if located:
        candidates.append(Path(located))
    candidates.append(Path.home() / '.local/bin/MicroXRCEAgent')
    for candidate in candidates:
        path = candidate.resolve()
        if path.is_file() and os.access(path, os.X_OK):
            return path
    raise ValueError('MicroXRCEAgent not found; install it or pass --xrce-agent PATH')


def apply_px4_sitl_clock_defaults(environment):
    """Use Gazebo's shared simulation clock for PX4 SITL DDS timestamps.

    PX4's external agent-clock synchronizer did not converge in generated-world
    lockstep runs, leaving DDS topic writers uncreated. PX4 HRT and ROS `/clock`
    already share Gazebo simulation time; keep message stamps in that domain.
    An explicit environment override remains available.
    """
    environment.setdefault('PX4_PARAM_UXRCE_DDS_SYNCT', '0')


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


def interrupt_on_sigterm(*_):
    """Treat SIGTERM like Ctrl+C, so the cleanup in main's finally runs.

    Mission Control sends SIGTERM when Ctrl+C cleanup takes longer than the step's timeout; Python's
    default SIGTERM action exits without running finally, leaving the bridge, XRCE agent and static TFs
    (started in their own sessions) running.
    """
    raise KeyboardInterrupt


def stop_all(processes, grace_s=8.0):
    """SIGTERM every process group at once, wait for all together, then SIGKILL what is left.

    Waiting up to 8 s per process one after another took longer than Mission Control's stop timeout with
    three drones.
    """
    for process in reversed(processes):
        terminate_process(process, signal.SIGTERM)
    deadline = time.monotonic() + grace_s
    while time.monotonic() < deadline and any(p.poll() is None for p in processes):
        time.sleep(0.1)
    for process in processes:
        if process.poll() is None:
            terminate_process(process, signal.SIGKILL)
            process.wait()


def main():
    signal.signal(signal.SIGTERM, interrupt_on_sigterm)
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--drones', type=int, choices=(1, 3), default=1, help='run one or three PX4 instances')
    parser.add_argument('--no-gui', action='store_true')
    parser.add_argument('--model', type=Path, default=ROOT / 'drone.sdf')
    parser.add_argument('--world', type=Path, default=ROOT / 'test_room.sdf',
                        help='SDF world to launch; for generated worlds it must declare drone_spawn_0..N')
    parser.add_argument('--px4-dir', type=Path, default=DEFAULT_PX4_DIR,
                        help='existing PX4-Autopilot checkout matching the workspace px4_msgs')
    parser.add_argument('--render-engine', help='Gazebo render engine, such as ogre (default: Gazebo picks, ogre2)')
    parser.add_argument('--xrce-agent', type=Path,
                        help='MicroXRCEAgent executable (default: PATH or ~/.local/bin/MicroXRCEAgent)')
    parser.add_argument('--no-xrce-agent', action='store_true',
                        help='use an agent started separately instead of managing one here')
    parser.add_argument('--xrce-port', type=int, default=8888,
                        help='UDP port for the PX4 uXRCE-DDS agent (default: 8888)')
    parser.add_argument('--drone-type', default='gz_x500',
                        help='PX4 airframe (default gz_x500: drone.sdf has a fixed camera, no gimbal)')
    parser.add_argument('--lidar', choices=sorted(LIDAR_PROFILES), default='full',
                        help='3D lidar profile: full (512x64 at 10 Hz) or light (256x16 at 5 Hz, for machines without a GPU)')
    args = parser.parse_args()
    if not shutil.which('gz') or not shutil.which('ros2'):
        parser.error('Run in Ubuntu with Gazebo installed and ROS 2 Jazzy sourced.')

    px4_dir = args.px4_dir.expanduser().resolve()
    if not (px4_dir / 'Tools' / 'simulation' / 'gz').is_dir():
        parser.error(f'PX4 Gazebo sources are missing from {px4_dir}. Set --px4-dir to a compatible checkout.')
    ensure_px4(px4_dir)
    airframe_id = autostart_id(px4_dir, args.drone_type)
    if not 1 <= args.xrce_port <= 65535:
        parser.error('--xrce-port must be between 1 and 65535')
    try:
        xrce_agent = None if args.no_xrce_agent else resolve_xrce_agent(args.xrce_agent)
    except ValueError as exc:
        parser.error(str(exc))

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
            make_world(model_path, args.drones, base_idx, spawn_source(source_world), lidar=args.lidar).write(launched_world, encoding='unicode')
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
            if xrce_agent:
                agent = subprocess.Popen(
                    [str(xrce_agent), 'udp4', '-p', str(args.xrce_port)],
                    env=env,
                    stdin=subprocess.DEVNULL,
                    start_new_session=True,
                )
                processes.append(agent)
                time.sleep(0.25)
                if agent.poll() is not None:
                    raise RuntimeError(
                        f'MicroXRCEAgent exited with code {agent.returncode}; '
                        f'UDP port {args.xrce_port} may already be occupied. '
                        'Use --no-xrce-agent when an external agent is running.')
                print(f'PX4 uXRCE-DDS agent listening on UDP {args.xrce_port}', flush=True)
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

            for offset in range(args.drones):
                instance = offset
                model_index = base_idx + offset
                px4_env = env.copy()
                px4_env['PX4_GZ_STANDALONE'] = '1'
                px4_env['PX4_GZ_WORLD'] = selected_world
                px4_env['PX4_GZ_MODEL_NAME'] = f'drone_{model_index}'
                px4_env['PX4_PARAM_NAV_DLL_ACT'] = '0'
                px4_env['PX4_PARAM_COM_LOW_BAT_ACT'] = '0'
                px4_env['PX4_PARAM_SIM_BAT_MIN_PCT'] = '100.0'
                px4_env['PX4_PARAM_COM_RCL_EXCEPT'] = '4'
                apply_px4_sitl_clock_defaults(px4_env)
                if offset == 0:
                    command = ['make', 'px4_sitl', args.drone_type]
                else:
                    # PX4's documented multi-vehicle path runs additional instances
                    # directly, with one unique -i number per vehicle.
                    px4_env['PX4_SYS_AUTOSTART'] = airframe_id
                    px4_env['PX4_SIM_MODEL'] = args.drone_type
                    command = [str(px4_dir / 'build' / 'px4_sitl_default' / 'bin' / 'px4'),
                               '-i', str(instance)]
                # stdin: a pipe that stays open and is never written. With Mission Control's closed stdin, PX4's
                # pxh shell read EOF in a loop and printed its prompt millions of times: 10-130 GB of
                # px4_fleet.log per run (ThinkBook, 2026-11-24).
                processes.append(subprocess.Popen(command, cwd=px4_dir, env=px4_env, stdin=subprocess.PIPE))

            print(f'Started {args.drones} drone(s) with PX4 ({args.drone_type}). Ctrl+C closes the simulation.', flush=True)
            px4_param_bin = px4_dir / 'build' / 'px4_sitl_default' / 'bin' / 'px4-param'
            params_sent = False
            start_time = time.monotonic()
            while all(p.poll() is None for p in processes):
                if not params_sent and time.monotonic() - start_time >= 5.0 and px4_param_bin.is_file():
                    results = [
                        subprocess.run(
                            [str(px4_param_bin), '--instance', str(offset), 'set', param_name, param_value],
                            stdin=subprocess.DEVNULL,
                            stdout=subprocess.DEVNULL,
                            stderr=subprocess.DEVNULL,
                            check=False,
                        )
                        for offset in range(args.drones)
                        for param_name, param_value in (
                            ('NAV_DLL_ACT', '0'),
                            ('COM_LOW_BAT_ACT', '0'),
                            ('SIM_BAT_MIN_PCT', '100.0'),
                            ('COM_RCL_EXCEPT', '4'),
                        )
                    ]
                    if all(r.returncode == 0 for r in results):
                        print(
                            f'Applied PX4 params on {args.drones} instance(s): NAV_DLL_ACT=0, COM_LOW_BAT_ACT=0, '
                            'SIM_BAT_MIN_PCT=100.0, COM_RCL_EXCEPT=4',
                            flush=True,
                        )
                        params_sent = True
                time.sleep(0.5)
            raise RuntimeError('Gazebo, PX4, or the ROS bridge stopped; check the output above.')
    except KeyboardInterrupt:
        pass
    finally:
        # A second Ctrl+C or SIGTERM must not cut the cleanup short.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        px4_shutdown_bin = px4_dir / 'build' / 'px4_sitl_default' / 'bin' / 'px4-shutdown'
        if px4_shutdown_bin.is_file():
            for instance in range(args.drones):
                try:
                    subprocess.run(
                        [str(px4_shutdown_bin), '--instance', str(instance)],
                        stdin=subprocess.DEVNULL,
                        stdout=subprocess.DEVNULL,
                        stderr=subprocess.DEVNULL,
                        check=False,
                        timeout=3,
                    )
                except subprocess.TimeoutExpired:
                    print(f'PX4 instance {instance} shutdown timed out. Stopping demo processes.', flush=True)
        stop_all(processes)


if __name__ == '__main__':
    main()
