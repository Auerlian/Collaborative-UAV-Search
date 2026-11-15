from glob import glob

from setuptools import find_packages, setup

package_name = 'drone_slam_sim'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/worlds', glob('worlds/*.sdf')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='you',
    maintainer_email='you@example.com',
    description='Three-room world, LiDAR/IMU drone and waypoint mission for SLAM.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'command_odometry = drone_slam_sim.command_odometry:main',
            'assignment_demo = drone_slam_sim.assignment_demo:main',
            'mission = drone_slam_sim.mission_node:main',
            'ground_truth = drone_slam_sim.ground_truth_node:main',
            'generate_world = drone_slam_sim.world_builder:main',
        ],
    },
)
