"""Phase 4+: three-room world + 3 drones (drone1, drone2, drone3) flying in parallel.

Default routes & altitudes (staggered so drones never collide in corridors):
  - drone1: spawns in room1 (0, 0),      route room1 -> room2 -> room3 -> room1, altitude 1.2 m
  - drone2: spawns in room2 (20, 0),     route room2 -> room3 -> room1 -> room2, altitude 1.6 m
  - drone3: spawns in room3 (10, 17.32), route room3 -> room1 -> room2 -> room3, altitude 2.0 m

Usage:
    ros2 launch drone_slam_sim multi_sim.launch.py
    ros2 launch drone_slam_sim multi_sim.launch.py gui:=false rviz:=false loops:=2
"""

import os
import tempfile
import xml.etree.ElementTree as ET

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from drone_slam_sim import world_geometry as geo
from drone_slam_sim.drone_model import LIDAR_OFFSET_Z, SPAWN_HEIGHT, drone_sdf
from drone_slam_sim.world_builder import WORLD_NAME

PKG = 'drone_slam_sim'

DRONE_CONFIGS = [
    {
        'name': 'drone1',
        'route': ['room1', 'room2', 'room3', 'room1'],
        'altitude': 1.2,
        'spawn_delay': 5.0,
    },
    {
        'name': 'drone2',
        'route': ['room2', 'room3', 'room1', 'room2'],
        'altitude': 1.6,
        'spawn_delay': 6.5,
    },
    {
        'name': 'drone3',
        'route': ['room3', 'room1', 'room2', 'room3'],
        'altitude': 2.0,
        'spawn_delay': 8.0,
    },
]


def _bridge_entry(ros_topic, gz_topic, ros_type, gz_type, direction='GZ_TO_ROS'):
    return {
        'ros_topic_name': ros_topic,
        'gz_topic_name': gz_topic,
        'ros_type_name': ros_type,
        'gz_type_name': gz_type,
        'direction': direction,
    }


def _all_bridge_entries(drone_names):
    entries = [_bridge_entry('/clock', '/clock', 'rosgraph_msgs/msg/Clock', 'gz.msgs.Clock')]
    for name in drone_names:
        entries.extend([
            _bridge_entry(f'/{name}/points', f'/{name}/lidar/points',
                          'sensor_msgs/msg/PointCloud2', 'gz.msgs.PointCloudPacked'),
            _bridge_entry(f'/{name}/imu', f'/{name}/imu',
                          'sensor_msgs/msg/Imu', 'gz.msgs.IMU'),
            _bridge_entry(f'/{name}/ground_truth/odom', f'/model/{name}/odometry',
                          'nav_msgs/msg/Odometry', 'gz.msgs.Odometry'),
            _bridge_entry(f'/{name}/cmd_vel', f'/model/{name}/cmd_vel',
                          'geometry_msgs/msg/Twist', 'gz.msgs.Twist', 'ROS_TO_GZ'),
        ])
    return entries


def _write_bridge_config(entries):
    f = tempfile.NamedTemporaryFile('w', prefix='multi_drone_bridge_', suffix='.yaml', delete=False)
    yaml.safe_dump(entries, f, sort_keys=False)
    f.close()
    return f.name


def _drone_nodes(cfg, *, mission, loops, spin, publish_gt_tf, tum_dir, assigned_drone, world_name, spawn_pose=None):
    name = cfg['name']
    route = cfg['route']
    altitude = cfg['altitude']
    spawn_delay = cfg['spawn_delay']
    start_x, start_y = geo.ROOM_CENTERS[route[0]]
    pose = spawn_pose or [start_x, start_y, SPAWN_HEIGHT, 0., 0., 0.]
    sim_time = {'use_sim_time': True}

    tum_file = os.path.join(tum_dir, f'gt_{name}.txt') if tum_dir else ''

    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        name=f'spawn_{name}',
        output='screen',
        arguments=[
            '-world', world_name,
            '-name', name,
            '-string', drone_sdf(name),
            '-x', str(pose[0]),
            '-y', str(pose[1]),
            '-z', str(pose[2]),
            '-Y', str(pose[5]),
        ],
    )

    nodes = [
        TimerAction(period=spawn_delay, actions=[spawn]),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name=f'{name}_lidar_tf',
            parameters=[sim_time],
            arguments=[
                '--z', str(LIDAR_OFFSET_Z),
                '--frame-id', f'{name}/base_link',
                '--child-frame-id', f'{name}/lidar_link',
            ],
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name=f'{name}_imu_tf',
            parameters=[sim_time],
            arguments=[
                '--frame-id', f'{name}/base_link',
                '--child-frame-id', f'{name}/imu_link',
            ],
        ),
        Node(
            package=PKG,
            executable='ground_truth',
            name=f'{name}_ground_truth',
            output='screen',
            parameters=[
                sim_time,
                {
                    'drone_name': name,
                    'publish_tf': publish_gt_tf,
                    'tum_file': tum_file,
                },
            ],
        ),
    ]

    if spawn_pose is not None:
        nodes.append(Node(package=PKG, executable='command_odometry',
                          name=f'{name}_command_odometry', output='screen',
                          parameters=[sim_time, {'drone_name': name,
                                                 'spawn_pose': [float(v) for v in pose]}]))
    if mission:
        nodes.append(
            Node(
                package=PKG,
                executable='mission',
                name=f'{name}_mission',
                output='screen',
                parameters=[
                    sim_time,
                    {
                        'drone_name': name,
                        'assigned_mode': spawn_pose is not None or name in assigned_drone.split(','),
                        'pose_topic': f'/{name}/pose_estimate' if spawn_pose else f'/{name}/ground_truth/odom',
                        'route': route,
                        'altitude': altitude,
                        'loops': loops,
                        'spin_in_rooms': spin,
                    },
                ],
            )
        )
    return nodes


def _as_bool(context, name):
    return LaunchConfiguration(name).perform(context).lower() in ('true', '1', 'yes')


def _launch_setup(context):
    share = get_package_share_directory(PKG)
    custom_world = LaunchConfiguration('world').perform(context)
    world = custom_world or os.path.join(share, 'worlds', f'{WORLD_NAME}.sdf')
    sdf_world = ET.parse(world).getroot().find('world')
    world_name = sdf_world.get('name')
    spawns = []
    if custom_world:
        for i in range(3):
            frame = sdf_world.find(f"frame[@name='drone_spawn_{i}']")
            if frame is None:
                raise ValueError(f'Missing drone_spawn_{i} in {world}')
            pose = [float(v) for v in frame.findtext('pose').split()]
            if len(pose) != 6 or frame.get('attached_to', 'world') != 'world':
                raise ValueError('Spawn frames must be world-relative x y z roll pitch yaw')
            spawns.append(pose)

    gz_args = f'-r {world}' if _as_bool(context, 'gui') \
        else f'-r -s --headless-rendering {world}'
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': gz_args, 'on_exit_shutdown': 'true'}.items(),
    )

    bridge_cfg = _write_bridge_config(_all_bridge_entries([c['name'] for c in DRONE_CONFIGS]))
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='multi_drone_bridge',
        output='screen',
        parameters=[{'config_file': bridge_cfg}],
    )

    mission = _as_bool(context, 'mission')
    loops = int(LaunchConfiguration('loops').perform(context))
    spin = _as_bool(context, 'spin_in_rooms')
    publish_gt_tf = _as_bool(context, 'publish_gt_tf')
    tum_dir = LaunchConfiguration('tum_dir').perform(context)

    actions = [gazebo, bridge]
    for i, cfg in enumerate(DRONE_CONFIGS):
        actions.extend(
            _drone_nodes(
                cfg,
                mission=mission,
                loops=loops,
                spin=spin,
                publish_gt_tf=publish_gt_tf,
                tum_dir=tum_dir,
                assigned_drone=LaunchConfiguration('assigned_drone').perform(context),
                world_name=world_name,
                spawn_pose=spawns[i] if spawns else None,
            )
        )

    if _as_bool(context, 'rviz'):
        actions.append(
            Node(
                package='rviz2',
                executable='rviz2',
                name='rviz2',
                arguments=['-d', os.path.join(share, 'config', 'phase1.rviz')],
                parameters=[{'use_sim_time': True}],
            )
        )
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='', description='SDF with three world-relative spawn frames'),
        DeclareLaunchArgument('assigned_drone', default_value=''),
        DeclareLaunchArgument('loops', default_value='1', description='0 = fly forever'),
        DeclareLaunchArgument('spin_in_rooms', default_value='true'),
        DeclareLaunchArgument('mission', default_value='true'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument(
            'publish_gt_tf',
            default_value='false',
            description='Keep false for SLAM so kiss_icp owns <drone>/odom -> <drone>/base_link',
        ),
        DeclareLaunchArgument(
            'tum_dir',
            default_value='',
            description='Optional folder to write gt_drone1.txt, gt_drone2.txt, gt_drone3.txt',
        ),
        OpaqueFunction(function=_launch_setup),
    ])
