"""Phase 1: three-room world + one drone + LiDAR/IMU + scripted mission.

Usage:
    ros2 launch drone_slam_sim sim.launch.py
    ros2 launch drone_slam_sim sim.launch.py gui:=false rviz:=true loops:=2
    ros2 launch drone_slam_sim sim.launch.py tum_file:=~/slam_runs/gt_drone1.txt

Everything drone-specific is generated from ``drone_name``. Phase 4 will
reuse ``drone_nodes()`` once per drone.
"""

import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, \
    TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from drone_slam_sim import world_geometry as geo
from drone_slam_sim.drone_model import LIDAR_OFFSET_Z, SPAWN_HEIGHT, drone_sdf
from drone_slam_sim.world_builder import WORLD_NAME

PKG = 'drone_slam_sim'


def _bridge_entry(ros_topic, gz_topic, ros_type, gz_type, direction='GZ_TO_ROS'):
    return {'ros_topic_name': ros_topic, 'gz_topic_name': gz_topic,
            'ros_type_name': ros_type, 'gz_type_name': gz_type, 'direction': direction}


def common_bridge_entries():
    """Topics shared by all drones (only bridge them once)."""
    return [_bridge_entry('/clock', '/clock', 'rosgraph_msgs/msg/Clock', 'gz.msgs.Clock')]


def drone_bridge_entries(name):
    """gz <-> ROS topic mapping for one drone."""
    return [
        _bridge_entry(f'/{name}/points', f'/{name}/lidar/points',
                      'sensor_msgs/msg/PointCloud2', 'gz.msgs.PointCloudPacked'),
        _bridge_entry(f'/{name}/imu', f'/{name}/imu',
                      'sensor_msgs/msg/Imu', 'gz.msgs.IMU'),
        _bridge_entry(f'/{name}/ground_truth/odom', f'/model/{name}/odometry',
                      'nav_msgs/msg/Odometry', 'gz.msgs.Odometry'),
        _bridge_entry(f'/{name}/cmd_vel', f'/model/{name}/cmd_vel',
                      'geometry_msgs/msg/Twist', 'gz.msgs.Twist', 'ROS_TO_GZ'),
    ]


def write_bridge_config(entries, prefix):
    f = tempfile.NamedTemporaryFile('w', prefix=prefix, suffix='.yaml', delete=False)
    yaml.safe_dump(entries, f, sort_keys=False)
    f.close()
    return f.name


def drone_nodes(name, x, y, yaw, *, mission, loops, spin, route, publish_gt_tf, tum_file,
                spawn_delay=3.0):
    """All processes for one drone: spawn, bridge, static TFs, ground truth, mission."""
    sim_time = {'use_sim_time': True}
    nodes = []

    spawn = Node(
        package='ros_gz_sim', executable='create', name=f'spawn_{name}', output='screen',
        arguments=['-world', WORLD_NAME, '-name', name, '-string', drone_sdf(name),
                   '-x', str(x), '-y', str(y), '-z', str(SPAWN_HEIGHT), '-Y', str(yaw)])
    # Give Gazebo a moment to load the world before spawning.
    nodes.append(TimerAction(period=spawn_delay, actions=[spawn]))

    nodes.append(Node(
        package='ros_gz_bridge', executable='parameter_bridge', name=f'{name}_bridge',
        output='screen',
        parameters=[{'config_file': write_bridge_config(drone_bridge_entries(name),
                                                        f'{name}_bridge_')}]))

    # Fixed sensor mounts (must match drone_model.py).
    nodes.append(Node(
        package='tf2_ros', executable='static_transform_publisher',
        name=f'{name}_lidar_tf', parameters=[sim_time],
        arguments=['--z', str(LIDAR_OFFSET_Z),
                   '--frame-id', f'{name}/base_link', '--child-frame-id', f'{name}/lidar_link']))
    nodes.append(Node(
        package='tf2_ros', executable='static_transform_publisher',
        name=f'{name}_imu_tf', parameters=[sim_time],
        arguments=['--frame-id', f'{name}/base_link', '--child-frame-id', f'{name}/imu_link']))

    nodes.append(Node(
        package=PKG, executable='ground_truth', name=f'{name}_ground_truth', output='screen',
        parameters=[sim_time, {'drone_name': name, 'publish_tf': publish_gt_tf,
                               'tum_file': tum_file}]))

    if mission:
        nodes.append(Node(
            package=PKG, executable='mission', name=f'{name}_mission', output='screen',
            parameters=[sim_time, {'drone_name': name, 'loops': loops,
                                   'spin_in_rooms': spin, 'route': route}]))
    return nodes


def _as_bool(context, name):
    return LaunchConfiguration(name).perform(context).lower() in ('true', '1', 'yes')


def _launch_setup(context):
    share = get_package_share_directory(PKG)
    world = os.path.join(share, 'worlds', f'{WORLD_NAME}.sdf')

    gz_args = f'-r {world}' if _as_bool(context, 'gui') \
        else f'-r -s --headless-rendering {world}'
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': gz_args, 'on_exit_shutdown': 'true'}.items())

    clock_bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', name='clock_bridge',
        parameters=[{'config_file': write_bridge_config(common_bridge_entries(), 'clock_bridge_')}])

    name = LaunchConfiguration('drone_name').perform(context)
    route = [r.strip() for r in LaunchConfiguration('route').perform(context).split(',')]
    start_x, start_y = geo.ROOM_CENTERS[route[0]]
    drone = drone_nodes(
        name, start_x, start_y, 0.0,
        mission=_as_bool(context, 'mission'),
        loops=int(LaunchConfiguration('loops').perform(context)),
        spin=_as_bool(context, 'spin_in_rooms'),
        route=route,
        publish_gt_tf=_as_bool(context, 'publish_gt_tf'),
        tum_file=LaunchConfiguration('tum_file').perform(context))

    actions = [gazebo, clock_bridge, *drone]
    if _as_bool(context, 'rviz'):
        actions.append(Node(
            package='rviz2', executable='rviz2', name='rviz2',
            arguments=['-d', os.path.join(share, 'config', 'phase1.rviz')],
            parameters=[{'use_sim_time': True}]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('drone_name', default_value='drone1'),
        DeclareLaunchArgument('route', default_value=','.join(geo.DEFAULT_ROUTE),
                              description='Comma-separated rooms; the drone spawns in the first'),
        DeclareLaunchArgument('loops', default_value='1', description='0 = fly forever'),
        DeclareLaunchArgument('spin_in_rooms', default_value='true'),
        DeclareLaunchArgument('mission', default_value='true',
                              description='false = spawn only (fly it yourself)'),
        DeclareLaunchArgument('gui', default_value='true', description='Gazebo GUI'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('publish_gt_tf', default_value='true',
                              description='world -> <drone>/base_link from ground truth. '
                                          'Set false from Phase 2 on.'),
        DeclareLaunchArgument('tum_file', default_value='',
                              description='Write ground truth to this TUM file (empty = off)'),
        OpaqueFunction(function=_launch_setup),
    ])
