"""Environment-independent launch file for the 3-drone Collaborative LiDAR SLAM stack.

Automatically checks for required Python libraries (open3d, gtsam, scipy, numpy)
and installs any missing ones via pip before starting:
  - 3x FAST-LIO2 LiDAR-Inertial odometry nodes (namespaced under /drone1, /drone2, /drone3)
  - 3x Keyframe + Scan Context processor nodes (drone_frontend / keyframe_processor)
  - 1x Central GTSAM Pose-Graph + Loop-Closure backend (slam_backend / slam_backend_node)
  - 1x Central OctoMap 3D occupancy server (octomap_server / octomap_server_node)

Launch the 3-drone simulation or drivers separately, e.g.:
  Terminal 1 (sim):   ros2 launch drone_slam_sim multi_sim.launch.py
  Terminal 2 (SLAM):  ros2 launch slam_backend multi_slam_stack.launch.py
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


# Map import module name -> pip package name
REQUIRED_PYTHON_LIBS = {
    'numpy': 'numpy',
    'scipy': 'scipy',
    'open3d': 'open3d',
    'gtsam': 'gtsam',
}

# Map ROS 2 package name -> apt package templates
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
    # 1. Check & auto-install Python libraries via pip
    missing_py = [
        pip_pkg
        for mod_name, pip_pkg in REQUIRED_PYTHON_LIBS.items()
        if importlib.util.find_spec(mod_name) is None
    ]
    if missing_py:
        if not auto_install:
            raise RuntimeError(
                f'[multi_slam_stack.launch.py] Missing Python libraries: {missing_py}. '
                f'Run: pip install {" ".join(missing_py)}'
            )
        print(f'[multi_slam_stack.launch.py] Installing missing Python libraries: {missing_py} ...')
        cmd = [sys.executable, '-m', 'pip', 'install', '--break-system-packages', *missing_py]
        try:
            subprocess.check_call(cmd)
        except subprocess.CalledProcessError:
            subprocess.check_call([sys.executable, '-m', 'pip', 'install', *missing_py])
        importlib.invalidate_caches()
        print('[multi_slam_stack.launch.py] Python libraries installed successfully.')

    # 2. Check & optionally auto-install apt ROS 2 packages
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
                f'[multi_slam_stack.launch.py] Missing ROS 2 apt packages: {missing_apt}. '
                f'Run: sudo apt install -y {" ".join(missing_apt)}'
            )
        print(f'[multi_slam_stack.launch.py] Installing missing ROS 2 apt packages: {missing_apt} ...')
        subprocess.check_call(['sudo', 'apt-get', 'update'])
        subprocess.check_call(['sudo', 'apt-get', 'install', '-y', *missing_apt])

    # 3. Verify workspace packages are built
    for ws_pkg in ('drone_measurements', 'fast_lio', frontend_pkg, backend_pkg):
        try:
            get_package_share_directory(ws_pkg)
        except PackageNotFoundError as exc:
            raise RuntimeError(
                f'\n[multi_slam_stack.launch.py] Workspace package "{ws_pkg}" is not built or sourced!\n'
                f'Run: colcon build --packages-select {ws_pkg} && source install/setup.bash'
            ) from exc

    print('[multi_slam_stack.launch.py] All required Python libraries (open3d, gtsam, scipy, numpy) '
          'and ROS 2 packages are ready.')


def _launch_setup(context):
    frontend_pkg = LaunchConfiguration('frontend_pkg').perform(context)
    frontend_exec = LaunchConfiguration('frontend_executable').perform(context)
    backend_pkg = LaunchConfiguration('backend_pkg').perform(context)
    backend_exec = LaunchConfiguration('backend_executable').perform(context)
    auto_install = _as_bool(context, 'auto_install_deps')

    _ensure_dependencies(frontend_pkg, backend_pkg, auto_install=auto_install)

    drone_names = [
        d.strip()
        for d in LaunchConfiguration('drones').perform(context).split(',')
        if d.strip()
    ]
    map_frame = LaunchConfiguration('map_frame').perform(context)
    use_sim_time = _as_bool(context, 'use_sim_time')
    octomap_res = float(LaunchConfiguration('octomap_resolution').perform(context))
    octomap_max_range = float(LaunchConfiguration('octomap_max_range').perform(context))
    kf_dist = float(LaunchConfiguration('keyframe_distance').perform(context))
    kf_voxel = float(LaunchConfiguration('keyframe_voxel_size').perform(context))

    drone1_spawn = _parse_xyzyaw(context, 'drone1_spawn')
    drone2_spawn = _parse_xyzyaw(context, 'drone2_spawn')
    drone3_spawn = _parse_xyzyaw(context, 'drone3_spawn')
    drone4_spawn = _parse_xyzyaw(context, 'drone4_spawn')
    drone5_spawn = _parse_xyzyaw(context, 'drone5_spawn')

    fastlio_config = os.path.join(
        get_package_share_directory('fast_lio'),
        'config',
        'sim_drone.yaml',
    )

    sim_time_param = {'use_sim_time': use_sim_time}
    actions = []

    # Per-drone front-end: FAST-LIO2 + KeyframeProcessor
    for drone_name in drone_names:
        actions.append(
            Node(
                package='fast_lio',
                executable='fastlio_mapping',
                namespace=drone_name,
                name='fastlio_mapping',
                output='screen',
                parameters=[
                    fastlio_config,
                    sim_time_param,
                    {
                        'common.lid_topic': f'/{drone_name}/points',
                        'common.imu_topic': f'/{drone_name}/imu',
                        'odom_frame': f'{drone_name}/odom',
                        'base_frame': f'{drone_name}/base_link',
                    },
                ],
                remappings=[
                    ('Odometry', f'/{drone_name}/kiss/odometry'),
                    ('/Odometry', f'/{drone_name}/kiss/odometry'),
                ],
            )
        )
        actions.append(
            Node(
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
        )

    # Central GTSAM Pose-Graph + Loop-Closure Backend
    actions.append(
        Node(
            package=backend_pkg,
            executable=backend_exec,
            name='slam_backend',
            output='screen',
            parameters=[
                sim_time_param,
                {
                    'drone1_spawn': drone1_spawn,
                    'drone2_spawn': drone2_spawn,
                    'drone3_spawn': drone3_spawn,
                    'drone4_spawn': drone4_spawn,
                    'drone5_spawn': drone5_spawn,
                },
            ],
        )
    )

    # Central OctoMap 3D Occupancy Server
    actions.append(
        Node(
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
                    'latch': True,
                },
            ],
            remappings=[
                ('cloud_in', '/octomap_cloud_in'),
            ],
        )
    )

    if _as_bool(context, 'rviz'):
        rviz_args = []
        try:
            sim_share = get_package_share_directory('drone_slam_sim')
            cfg = os.path.join(sim_share, 'config', 'multi_slam_stress.rviz')
            if os.path.isfile(cfg):
                rviz_args = ['-d', cfg]
        except PackageNotFoundError:
            pass
        actions.append(
            Node(
                package='rviz2',
                executable='rviz2',
                name='slam_rviz2',
                output='screen',
                arguments=rviz_args,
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
        DeclareLaunchArgument(
            'drones',
            default_value='drone1,drone2,drone3',
            description='Comma-separated list of drone namespaces',
        ),
        DeclareLaunchArgument(
            'drone1_spawn',
            default_value='0.0,0.0,0.0,0.0',
            description='Initial [x,y,z,yaw] (m, rad) of drone1 relative to map frame',
        ),
        DeclareLaunchArgument(
            'drone2_spawn',
            default_value='20.0,0.0,0.0,0.0',
            description='Initial [x,y,z,yaw] (m, rad) of drone2 relative to map frame',
        ),
        DeclareLaunchArgument(
            'drone3_spawn',
            default_value='10.0,17.320508,0.0,0.0',
            description='Initial [x,y,z,yaw] (m, rad) of drone3 relative to map frame',
        ),
        DeclareLaunchArgument('drone4_spawn', default_value='0.0,0.0,0.0,0.0'),
        DeclareLaunchArgument('drone5_spawn', default_value='0.0,0.0,0.0,0.0'),
        DeclareLaunchArgument('map_frame', default_value='map'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('keyframe_distance', default_value='0.35'),
        DeclareLaunchArgument('keyframe_voxel_size', default_value='0.20'),
        DeclareLaunchArgument('octomap_resolution', default_value='0.20'),
        DeclareLaunchArgument('octomap_max_range', default_value='20.0'),
        DeclareLaunchArgument('rviz', default_value='false'),
        OpaqueFunction(function=_launch_setup),
    ])