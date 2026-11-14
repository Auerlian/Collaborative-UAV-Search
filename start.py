"""Start the shared test room and ROS bridges: python3 start.py --drones 3."""
import argparse
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import time
import xml.etree.ElementTree as ET


ROOT = Path(__file__).resolve().parent


def make_world(model_path, count):
    tree = ET.parse(ROOT / 'world.sdf')
    world = tree.getroot().find('world')
    model = ET.parse(model_path).getroot().find('model')
    if model is None or model.get('name') != 'drone_0':
        raise ValueError('The drone SDF must contain a model named drone_0')
    template = ET.tostring(model, encoding='unicode')
    # Generated worlds name their safe start poses; the fixed room has none and uses the default.
    spawns = {frame.get('name'): frame.findtext('pose') for frame in world.findall('frame')}
    for i in range(count):
        drone = ET.fromstring(template.replace('drone_0', f'drone_{i}'))
        drone.find('pose').text = spawns.get(f'drone_spawn_{i}', f'1.5 {1.5 + i} 0.06 0 0 0')
        world.append(drone)
    return tree


def bridge_topics(count):
    topics = ['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock']
    remaps = []
    for i in range(count):
        ns = f'/drone_{i}'
        for suffix, ros_type, gz_type, direction in [
            ('gazebo/command/twist', 'geometry_msgs/msg/Twist', 'Twist', ']'),
            ('enable', 'std_msgs/msg/Bool', 'Boolean', ']'),
            ('odom', 'nav_msgs/msg/Odometry', 'Odometry', '['),
            ('scan', 'sensor_msgs/msg/LaserScan', 'LaserScan', '['),
            ('image', 'sensor_msgs/msg/Image', 'Image', '['),
        ]:
            topics.append(f'{ns}/{suffix}@{ros_type}{direction}gz.msgs.{gz_type}')
        remaps += ['-r', f'{ns}/gazebo/command/twist:={ns}/cmd_vel',
                   '-r', f'{ns}/odom:=/evaluation/drone_{i}/ground_truth']
    return topics + ['--ros-args'] + remaps


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--drones', type=int, choices=(1, 3), default=1)
    parser.add_argument('--no-gui', action='store_true')
    parser.add_argument('--model', type=Path, default=ROOT / 'drone.sdf')
    parser.add_argument('--render-engine', help='Gazebo render engine, such as ogre (default: Gazebo picks, ogre2)')
    args = parser.parse_args()
    if not shutil.which('gz') or not shutil.which('ros2'):
        parser.error('Run in Ubuntu with Gazebo installed and ROS 2 Jazzy sourced.')
    env = os.environ.copy()
    env['GZ_PARTITION'] = f'robotics_starter_{os.getpid()}'
    print(f"Gazebo partition: {env['GZ_PARTITION']}", flush=True)
    processes = []
    try:
        with tempfile.TemporaryDirectory(prefix='robotics-starter-') as folder:
            world_path = Path(folder) / 'world.sdf'
            make_world(args.model.resolve(), args.drones).write(world_path, encoding='unicode')
            processes.append(subprocess.Popen(
                ['gz', 'sim', '-r'] + (['-s'] if args.no_gui else [])
                + (['--render-engine', args.render_engine] if args.render_engine else []) + [str(world_path)], env=env))
            processes.append(subprocess.Popen(
                ['ros2', 'run', 'ros_gz_bridge', 'parameter_bridge'] + bridge_topics(args.drones), env=env))
            print(f'Started {args.drones} drone(s). Ctrl+C closes the simulation.', flush=True)
            while all(p.poll() is None for p in processes):
                time.sleep(0.5)
            raise RuntimeError('Gazebo or the ROS bridge stopped; check the output above.')
    except KeyboardInterrupt:
        pass
    finally:
        for process in reversed(processes):
            if process.poll() is None:
                process.terminate()
        for process in processes:
            try:
                process.wait(timeout=8)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()


if __name__ == '__main__':
    main()
