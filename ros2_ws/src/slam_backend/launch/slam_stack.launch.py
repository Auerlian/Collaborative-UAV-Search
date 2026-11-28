"""Environment-independent launch file for the single-drone 3D LiDAR SLAM stack.

Automatically checks for required Python libraries (open3d, gtsam, scipy, numpy)
and installs any missing ones via pip before starting:
  1. FAST-LIO2 LiDAR-Inertial odometry (fast_lio / fastlio_mapping)
  2. Keyframe + Scan Context processor (drone_frontend / keyframe_processor)
  3. GTSAM Pose-Graph + Loop-Closure backend (slam_backend / slam_backend_node)
  4. OctoMap 3D occupancy server (octomap_server / octomap_server_node)
  5. Optional RViz2 viewer

Launch the simulation (or real drone driver) separately, e.g.:
  Terminal 1 (sim):   ros2 launch drone_slam_sim single_fullness_sim.launch.py
  Terminal 2 (SLAM):  ros2 launch slam_backend slam_stack.launch.py \
                        drone1_spawn:="-0.70,6.20,0.08,-1.570796" \
                        rviz:=true
"""

import importlib.util
import os
import subprocess
import sys

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


REQUIRED_PYTHON_LIBS = {
    'numpy': 'numpy',
    'scipy': 'scipy',
    'open3d': 'open3d',
    'gtsam': 'gtsam',
}

REQUIRED_APT_ROS_PACKAGES = {
    'octomap_server': [
        'ros-{distro}-octomap-server',
        'ros-{distro}-octomap-msgs',
        'ros-{distro}-octomap-rviz-plugins',
    ],
}


def _as_bool(context, name: str) -> bool:
    return LaunchConfiguration(name).perform(context).lower() in ('true', '1', 'yes')


def _parse_xyzyaw(context, name: str) -> list[float]:
    raw = LaunchConfiguration(name).perform(context)
    vals = [float(v.strip()) for v in raw.split(',') if v.strip()]
    if len(vals) == 3:
        vals.append(0.0)
    if len(vals) != 4:
        raise ValueError(f'Launch argument "{name}" must be "x,y,z" or "x,y,z,yaw" (got "{raw}")')
    return vals


def _ensure_dependencies(frontend_pkg: str, backend_pkg: str, auto_install: bool = True) -> None:
    """Check required Python libraries and ROS 2 packages; auto-install if missing."""
    missing_py = [
        pip_pkg
        for mod_name, pip_pkg in REQUIRED_PYTHON_LIBS.items()
        if importlib.util.find_spec(mod_name) is None
    ]
    if missing_py:
        if not auto_install:
            raise RuntimeError(
                f'[slam_stack.launch.py] Missing Python libraries: {missing_py}. '
                f'Run: pip install {" ".join(missing_py)}'
            )
        print(f'[slam_stack.launch.py] Installing missing Python libraries: {missing_py} ...')
        cmd = [sys.executable, '-m', 'pip', 'install', '--break-system-packages', *missing_py]
        try:
            subprocess.check_call(cmd)
        except subprocess.CalledProcessError:
            subprocess.check_call([sys.executable, '-m', 'pip', 'install', *missing_py])
        importlib.invalidate_caches()
        print('[slam_stack.launch.py] Python libraries installed successfully.')

    distro = os.environ.get('ROS_DISTRO', 'jazzy')
    missing_apt = []
    for ros_pkg, apt_templates in REQUIRED_APT_ROS_PACKAGES.items():
        try:
            get_package_share_directory(ros_pkg)
        except PackageNotFoundError:
            missing_apt.extend(t.format(distro=distro) for t in apt_templates)

    if missing_apt:
        if not auto_install:
            raise RuntimeError(
                f'[slam_stack.launch.py] Missing ROS 2 apt packages: {missing_apt}. '
                f'Run: sudo apt install -y {" ".join(missing_apt)}'
            )
        print(f'[slam_stack.launch.py] Installing missing ROS 2 apt packages: {missing_apt} ...')
        subprocess.check_call(['sudo', 'apt-get', 'update'])
        subprocess.check_call(['sudo', 'apt-get', 'install', '-y', *missing_apt])

    for ws_pkg in ('drone_measurements', 'fast_lio', frontend_pkg, backend_pkg):
        try:
            get_package_share_directory(ws_pkg)
        except PackageNotFoundError as exc:
            raise RuntimeError(
                f'\n[slam_stack.launch.py] Workspace package "{ws_pkg}" is not built or sourced!\n'
                f'Run: colcon build --packages-select {ws_pkg} && source install/setup.bash'
            ) from exc

    print('[slam_stack.launch.py] All required Python libraries (open3d, gtsam, scipy, numpy) '
          'and ROS 2 packages are ready.')


def _default_rviz_args() -> list[str]:
    try:
        sim_share = get_package_share_directory('drone_slam_sim')
        cfg = os.path.join(sim_share, 'config', 'multi_slam_stress.rviz')
        if os.path.isfile(cfg):
            return ['-d', cfg]
    except PackageNotFoundError:
        pass
    return []


def _launch_setup(context):
    frontend_pkg = LaunchConfiguration('frontend_pkg').perform(context)
    frontend_exec = LaunchConfiguration('frontend_executable').perform(context)
    backend_pkg = LaunchConfiguration('backend_pkg').perform(context)
    backend_exec = LaunchConfiguration('backend_executable').perform(context)
    auto_install = _as_bool(context, 'auto_install_deps')

    _ensure_dependencies(frontend_pkg, backend_pkg, auto_install=auto_install)

    drone_name = LaunchConfiguration('drone_name').perform(context).strip() or 'drone1'
    points_topic = LaunchConfiguration('points_topic').perform(context).strip() or f'/{drone_name}/points'
    imu_topic = LaunchConfiguration('imu_topic').perform(context).strip() or f'/{drone_name}/imu'
    base_frame = LaunchConfiguration('base_frame').perform(context).strip() or f'{drone_name}/base_link'
    odom_frame = LaunchConfiguration('odom_frame').perform(context).strip() or f'{drone_name}/odom'
    map_frame = LaunchConfiguration('map_frame').perform(context)
    use_sim_time = _as_bool(context, 'use_sim_time')
    octomap_res = float(LaunchConfiguration('octomap_resolution').perform(context))
    octomap_max_range = float(LaunchConfiguration('octomap_max_range').perform(context))
    kf_dist = float(LaunchConfiguration('keyframe_distance').perform(context))
    kf_voxel = float(LaunchConfiguration('keyframe_voxel_size').perform(context))
    drone1_spawn = _parse_xyzyaw(context, 'drone1_spawn')

    fastlio_config = os.path.join(
        get_package_share_directory('fast_lio'),
        'config',
        'sim_drone.yaml',
    )

    sim_time_param = {'use_sim_time': use_sim_time}

    # 1. Front-end: FAST-LIO2 LiDAR-Inertial Odometry
    fastlio_node = Node(
        package='fast_lio',
        executable='fastlio_mapping',
        namespace=drone_name,
        name='fastlio_mapping',
        output='screen',
        parameters=[
            fastlio_config,
            sim_time_param,
            {
                'common.lid_topic': points_topic,
                'common.imu_topic': imu_topic,
                'odom_frame': odom_frame,
                'base_frame': base_frame,
            },
        ],
        remappings=[
            ('Odometry', f'/{drone_name}/kiss/odometry'),
            ('/Odometry', f'/{drone_name}/kiss/odometry'),
        ],
    )

    # 2. Keyframe + Scan Context Processor (drone_frontend)
    keyframe_node = Node(
        package=frontend_pkg,
        executable=frontend_exec,
        name=f'{drone_name}_keyframe_processor',
        output='screen',
        parameters=[
            sim_time_param,
            {
                'drone_name': drone_name,
                'keyframe_distance': kf_dist,
                'voxel_size': kf_voxel,
            },
        ],
    )

    # 3. GTSAM Pose-Graph + Loop-Closure Backend (slam_backend)
    backend_node = Node(
        package=backend_pkg,
        executable=backend_exec,
        name='slam_backend',
        output='screen',
        parameters=[
            sim_time_param,
            {f'{drone_name}_spawn': drone1_spawn},
        ],
    )

    # 4. OctoMap 3D Occupancy Server (octomap_server)
    octomap_node = Node(
        package='octomap_server',
        executable='octomap_server_node',
        name='octomap_server',
        output='screen',
        parameters=[
            sim_time_param,
            {
                'frame_id': map_frame,
                'resolution': octomap_res,
                'sensor_model.max_range': octomap_max_range,
                'sensor_model.hit': 0.65,
                'sensor_model.miss': 0.35,
                'sensor_model.min': 0.12,
                'sensor_model.max': 0.90,
                'latch': False,
            },
        ],
        remappings=[
            ('cloud_in', '/octomap_cloud_in'),
        ],
    )

    actions = [
        fastlio_node,
        keyframe_node,
        backend_node,
        octomap_node,
    ]

    if _as_bool(context, 'rviz'):
        actions.append(
            Node(
                package='rviz2',
                executable='rviz2',
                name='slam_rviz2',
                output='screen',
                arguments=_default_rviz_args(),
                parameters=[sim_time_param],
            )
        )

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'auto_install_deps',
            default_value='true',
            description='Automatically pip/apt install missing dependencies before launching',
        ),
        DeclareLaunchArgument('frontend_pkg', default_value='drone_frontend'),
        DeclareLaunchArgument('frontend_executable', default_value='keyframe_processor'),
        DeclareLaunchArgument('backend_pkg', default_value='slam_backend'),
        DeclareLaunchArgument('backend_executable', default_value='slam_backend_node'),
        DeclareLaunchArgument('drone_name', default_value='drone1'),
        DeclareLaunchArgument('points_topic', default_value='/drone1/points'),
        DeclareLaunchArgument('imu_topic', default_value='/drone1/imu'),
        DeclareLaunchArgument('base_frame', default_value='drone1/base_link'),
        DeclareLaunchArgument('odom_frame', default_value='drone1/odom'),
        DeclareLaunchArgument(
            'drone1_spawn',
            default_value='0.0,0.0,0.0,0.0',
            description='Initial [x,y,z,yaw] (m, rad) of drone1 relative to map frame',
        ),
        DeclareLaunchArgument('map_frame', default_value='map'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('keyframe_distance', default_value='0.35'),
        DeclareLaunchArgument('keyframe_voxel_size', default_value='0.20'),
        DeclareLaunchArgument('octomap_resolution', default_value='0.20'),
        DeclareLaunchArgument('octomap_max_range', default_value='20.0'),
        DeclareLaunchArgument('rviz', default_value='false'),
        OpaqueFunction(function=_launch_setup),
    ])
