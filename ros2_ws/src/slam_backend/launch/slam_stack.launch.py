"""Environment-independent launch file for the full 3D LiDAR SLAM stack.

Automatically checks for required Python libraries (open3d, gtsam, scipy, numpy)
and installs any missing ones via pip before starting:
  1. KISS-ICP LiDAR odometry (kiss_icp / kiss_icp_node)
  2. Keyframe + Scan Context processor (drone_frontend / keyframe_processor)
  3. GTSAM Pose-Graph + Loop-Closure backend (slam_backend / slam_backend_node)
  4. OctoMap 3D occupancy server (octomap_server / octomap_server_node)
  5. Optional RViz2 viewer

Launch the simulation (or real drone driver) separately, e.g.:
  Terminal 1 (sim):   ros2 launch drone_slam_sim sim.launch.py publish_gt_tf:=false rviz:=false
  Terminal 2 (SLAM):  ros2 launch slam_backend slam_stack.launch.py
"""

import importlib.util
import math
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

# Map ROS 2 package name -> apt package suffix (or None for workspace packages)
REQUIRED_APT_ROS_PACKAGES = {
    'kiss_icp': ['ros-{distro}-kiss-icp'],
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
    values = [float(value.strip()) for value in raw.split(',') if value.strip()]
    if len(values) == 3:
        values.append(0.0)
    if len(values) != 4 or not all(math.isfinite(value) for value in values):
        raise ValueError(f'Launch argument "{name}" must be finite "x,y,z" or "x,y,z,yaw" (got "{raw}")')
    return values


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
                f'[slam_stack.launch.py] Missing Python libraries: {missing_py}. '
                f'Run: pip install {" ".join(missing_py)}'
            )
        print(f'[slam_stack.launch.py] Installing missing Python libraries: {missing_py} ...')
        cmd = [sys.executable, '-m', 'pip', 'install', '--break-system-packages', *missing_py]
        try:
            subprocess.check_call(cmd)
        except subprocess.CalledProcessError:
            # Fallback for older pip versions that do not have --break-system-packages
            subprocess.check_call([sys.executable, '-m', 'pip', 'install', *missing_py])
        importlib.invalidate_caches()
        print('[slam_stack.launch.py] Python libraries installed successfully.')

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
                f'[slam_stack.launch.py] Missing ROS 2 apt packages: {missing_apt}. '
                f'Run: sudo apt install -y {" ".join(missing_apt)}'
            )
        print(f'[slam_stack.launch.py] Installing missing ROS 2 apt packages: {missing_apt} ...')
        subprocess.check_call(['sudo', 'apt-get', 'update'])
        subprocess.check_call(['sudo', 'apt-get', 'install', '-y', *missing_apt])

    # 3. Verify workspace packages are built
    for ws_pkg in ('drone_measurements', frontend_pkg, backend_pkg):
        try:
            get_package_share_directory(ws_pkg)
        except PackageNotFoundError as exc:
            raise RuntimeError(
                f'\n[slam_stack.launch.py] Workspace package "{ws_pkg}" is not built or sourced!\n'
                f'Run: colcon build --packages-select {ws_pkg} && source install/setup.bash'
            ) from exc

    print('[slam_stack.launch.py] All required Python libraries (open3d, gtsam, scipy, numpy) '
          'and ROS 2 packages are ready.')


def _launch_setup(context):
    frontend_pkg = LaunchConfiguration('frontend_pkg').perform(context)
    frontend_exec = LaunchConfiguration('frontend_executable').perform(context)
    backend_pkg = LaunchConfiguration('backend_pkg').perform(context)
    backend_exec = LaunchConfiguration('backend_executable').perform(context)
    auto_install = _as_bool(context, 'auto_install_deps')

    _ensure_dependencies(frontend_pkg, backend_pkg, auto_install=auto_install)

    drone_name = LaunchConfiguration('drone_name').perform(context)
    points_topic = LaunchConfiguration('points_topic').perform(context)
    base_frame = LaunchConfiguration('base_frame').perform(context)
    odom_frame = LaunchConfiguration('odom_frame').perform(context)
    map_frame = LaunchConfiguration('map_frame').perform(context)
    use_sim_time = _as_bool(context, 'use_sim_time')
    deskew = _as_bool(context, 'deskew')
    max_range = float(LaunchConfiguration('max_range').perform(context))
    min_range = float(LaunchConfiguration('min_range').perform(context))
    octomap_res = float(LaunchConfiguration('octomap_resolution').perform(context))
    octomap_max_range = float(LaunchConfiguration('octomap_max_range').perform(context))
    drone1_spawn = _parse_xyzyaw(context, 'drone1_spawn')

    sim_time_param = {'use_sim_time': use_sim_time}

    # 1. Front-end: KISS-ICP Odometry (launched directly so all parameters apply)
    kiss_icp_node = Node(
        package='kiss_icp',
        executable='kiss_icp_node',
        namespace=drone_name,
        name='kiss_icp_node',
        output='screen',
        remappings=[
            ('pointcloud_topic', points_topic),
        ],
        parameters=[
            sim_time_param,
            {
                'base_frame': base_frame,
                'lidar_odom_frame': odom_frame,
                'publish_odom_tf': True,
                'invert_odom_tf': False,
                'publish_debug_clouds': False,
                'max_range': max_range,
                'min_range': min_range,
                'deskew': deskew,
                'data.max_range': max_range,
                'data.min_range': min_range,
                'data.deskew': deskew,
                'max_points_per_voxel': 20,
                'initial_threshold': 2.0,
                'min_motion_th': 0.1,
            },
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
            {'drone_name': drone_name, 'min_range': min_range, 'max_range': max_range,
             'map_scan_period': float(LaunchConfiguration('map_scan_period').perform(context))},
        ],
    )

    # 3. GTSAM Pose-Graph + Loop-Closure Backend (slam_backend)
    backend_node = Node(
        package=backend_pkg,
        executable=backend_exec,
        name='slam_backend',
        output='screen',
        parameters=[sim_time_param, {'drone1_spawn': drone1_spawn}],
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
                    'latch': True,
            },
        ],
        remappings=[
            ('cloud_in', '/octomap_cloud_in'),
        ],
    )

    pose_adapter = Node(
        package='drone_flight',
        executable='slam_pose_adapter',
        name=f'{drone_name}_slam_pose_adapter',
        output='screen',
        parameters=[sim_time_param, {
            'odom_topic': f'/{drone_name}/kiss/odometry',
            'output_topic': f'/mission_planner/{drone_name}/slam_pose',
            'map_frame': map_frame,
            'base_frame': base_frame,
            'map_origin_x': drone1_spawn[0],
            'map_origin_y': drone1_spawn[1],
            'map_origin_z': drone1_spawn[2],
            'px4_local_position_topic': LaunchConfiguration('px4_local_position_topic'),
            'require_px4_position': (_as_bool(context, 'require_px4_position')
                                     or _as_bool(context, 'require_px4_height')),
        }],
    )

    actions = [
        kiss_icp_node,
        keyframe_node,
        backend_node,
        octomap_node,
        pose_adapter,
    ]

    if _as_bool(context, 'rviz'):
        actions.append(
            Node(
                package='rviz2',
                executable='rviz2',
                name='slam_rviz2',
                output='screen',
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
        DeclareLaunchArgument(
            'frontend_pkg',
            default_value='drone_frontend',
            description='ROS 2 package containing the KeyframeProcessor executable',
        ),
        DeclareLaunchArgument(
            'frontend_executable',
            default_value='keyframe_processor',
            description='Console script name in drone_frontend/setup.py',
        ),
        DeclareLaunchArgument(
            'backend_pkg',
            default_value='slam_backend',
            description='ROS 2 package containing the SlamBackendNode executable',
        ),
        DeclareLaunchArgument(
            'backend_executable',
            default_value='slam_backend_node',
            description='Console script name in slam_backend/setup.py',
        ),
        DeclareLaunchArgument('drone_name', default_value='drone1'),
        DeclareLaunchArgument('points_topic', default_value='/drone1/points'),
        DeclareLaunchArgument('base_frame', default_value='drone1/base_link'),
        DeclareLaunchArgument('odom_frame', default_value='drone1/odom'),
        DeclareLaunchArgument('map_frame', default_value='map'),
        DeclareLaunchArgument(
            'px4_local_position_topic', default_value='',
            description='Optional PX4 VehicleLocalPosition topic; set require_px4_position:=true to require fresh valid XYZ'),
        DeclareLaunchArgument('require_px4_position', default_value='false'),
        # Deprecated launch argument retained for existing run commands.
        DeclareLaunchArgument('require_px4_height', default_value='false'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('deskew', default_value='false'),
        DeclareLaunchArgument('max_range', default_value='40.0'),
        DeclareLaunchArgument('min_range', default_value='0.5'),
        DeclareLaunchArgument('octomap_resolution', default_value='0.20'),
        DeclareLaunchArgument('octomap_max_range', default_value='20.0'),
        DeclareLaunchArgument(
            'map_scan_period', default_value='0.5',
            description='Seconds between scans sent to OctoMap between keyframes (0 = keyframes only)'),
        DeclareLaunchArgument(
            'drone1_spawn',
            default_value='0.0,0.0,0.0,0.0',
            description='Initial [x,y,z,yaw] of drone1 in the SLAM map frame',
        ),
        DeclareLaunchArgument('rviz', default_value='false'),
        OpaqueFunction(function=_launch_setup),
    ])
