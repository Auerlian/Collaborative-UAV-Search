"""Environment-independent launch file for the full 3D LiDAR SLAM stack.

Checks that required Python libraries (open3d, gtsam, scipy, numpy) and ROS 2
packages (kiss_icp, octomap_server, drone_measurements, drone_frontend,
slam_backend) are installed before starting:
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

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


REQUIRED_PYTHON_LIBS = {
    'numpy': 'pip install numpy',
    'scipy': 'pip install scipy',
    'open3d': 'pip install open3d',
    'gtsam': 'pip install gtsam',
}

REQUIRED_ROS_PACKAGES = {
    'kiss_icp': 'sudo apt install ros-$ROS_DISTRO-kiss-icp  (or build kiss-icp from source)',
    'octomap_server': (
        'sudo apt install ros-$ROS_DISTRO-octomap-server '
        'ros-$ROS_DISTRO-octomap-msgs ros-$ROS_DISTRO-octomap-rviz-plugins'
    ),
    'drone_measurements': 'colcon build --packages-select drone_measurements && source install/setup.bash',
    'drone_frontend': 'colcon build --packages-select drone_frontend && source install/setup.bash',
    'slam_backend': 'colcon build --packages-select slam_backend && source install/setup.bash',
}


def _as_bool(context, name: str) -> bool:
    return LaunchConfiguration(name).perform(context).lower() in ('true', '1', 'yes')


def _check_dependencies(frontend_pkg: str, backend_pkg: str) -> None:
    """Verify required Python libraries and ROS 2 packages exist before launching."""
    missing_py = []
    for mod_name, install_hint in REQUIRED_PYTHON_LIBS.items():
        if importlib.util.find_spec(mod_name) is None:
            missing_py.append(f'  - Python module "{mod_name}" is missing -> {install_hint}')

    missing_ros = []
    ros_pkgs = dict(REQUIRED_ROS_PACKAGES)
    ros_pkgs[frontend_pkg] = f'colcon build --packages-select {frontend_pkg} && source install/setup.bash'
    ros_pkgs[backend_pkg] = f'colcon build --packages-select {backend_pkg} && source install/setup.bash'
    for pkg_name, install_hint in ros_pkgs.items():
        try:
            get_package_share_directory(pkg_name)
        except PackageNotFoundError:
            missing_ros.append(f'  - ROS 2 package "{pkg_name}" not found -> {install_hint}')

    if missing_py or missing_ros:
        details = '\n'.join(missing_py + missing_ros)
        raise RuntimeError(
            f'\n[slam_stack.launch.py] Missing dependencies detected!\n{details}\n'
            'Install/build the missing items above and re-run the launch command.'
        )

    print('[slam_stack.launch.py] All required Python libraries (open3d, gtsam, scipy, numpy) '
          'and ROS 2 packages (kiss_icp, octomap_server, drone_measurements, '
          f'{frontend_pkg}, {backend_pkg}) are installed.')


def _launch_setup(context):
    frontend_pkg = LaunchConfiguration('frontend_pkg').perform(context)
    frontend_exec = LaunchConfiguration('frontend_executable').perform(context)
    backend_pkg = LaunchConfiguration('backend_pkg').perform(context)
    backend_exec = LaunchConfiguration('backend_executable').perform(context)

    _check_dependencies(frontend_pkg, backend_pkg)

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
            {'drone_name': drone_name},
        ],
    )

    # 3. GTSAM Pose-Graph + Loop-Closure Backend (slam_backend)
    backend_node = Node(
        package=backend_pkg,
        executable=backend_exec,
        name='slam_backend',
        output='screen',
        parameters=[sim_time_param],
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
                'latch': False,
            },
        ],
        remappings=[
            ('cloud_in', '/octomap_cloud_in'),
        ],
    )

    actions = [
        kiss_icp_node,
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
                parameters=[sim_time_param],
            )
        )

    return actions


def generate_launch_description():
    return LaunchDescription([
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
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('deskew', default_value='false'),
        DeclareLaunchArgument('max_range', default_value='40.0'),
        DeclareLaunchArgument('min_range', default_value='0.5'),
        DeclareLaunchArgument('octomap_resolution', default_value='0.20'),
        DeclareLaunchArgument('octomap_max_range', default_value='20.0'),
        DeclareLaunchArgument('rviz', default_value='false'),
        OpaqueFunction(function=_launch_setup),
    ])
