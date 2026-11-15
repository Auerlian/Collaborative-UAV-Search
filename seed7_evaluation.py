"""Evaluation only: log simulator truth and conservative collision-box clearance.

No publications; never used as mission-control or flight input.
"""
import json
import math
import sys
import xml.etree.ElementTree as ET
import numpy as np
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry


def transform(text):
    x, y, z, r, p, a = map(float, (text or '0 0 0 0 0 0').split())
    cr, sr, cp, sp, ca, sa = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(a), math.sin(a)
    t = np.eye(4)
    t[:3, :3] = [[ca*cp, ca*sp*sr-sa*cr, ca*sp*cr+sa*sr],
                 [sa*cp, sa*sp*sr+ca*cr, sa*sp*cr-ca*sr], [-sp, cp*sr, cp*cr]]
    t[:3, 3] = [x, y, z]
    return t


def collision_boxes(path):
    boxes = []
    world = ET.parse(path).getroot().find('world')
    for model in world.findall('model'):
        name = model.get('name')
        for link in model.findall('link'):
            for collision in link.findall('collision'):
                size = collision.findtext('geometry/box/size')
                if size is None:
                    raise ValueError(f'Unsupported collision shape: {name}')
                half = np.array(list(map(float, size.split()))) / 2
                t = transform(model.findtext('pose')) @ transform(link.findtext('pose')) @ transform(collision.findtext('pose'))
                centre = t[:3, 3]
                extent = np.abs(t[:3, :3]) @ half
                category = 'ceiling' if name == 'ceiling' else 'wall' if 'wall' in name else 'floor' if name == 'floor' else 'furniture'
                boxes.append((name, category, centre - extent, centre + extent))
    return boxes


def clearance(point, box):
    _, _, lo, hi = box
    # Conservative axis-aligned flight envelope covers body, arms and rotors.
    envelope = np.array([.35, .35, .12])
    delta = np.maximum(lo - envelope - point, point - hi - envelope)
    return float(np.linalg.norm(np.maximum(delta, 0))) if np.any(delta > 0) else float(max(delta))


class Evaluation(Node):
    def __init__(self, path):
        super().__init__('seed7_evaluation')
        self.boxes = collision_boxes(path)
        self.count = {}
        self.minimum = {}
        for drone in ('drone1', 'drone2', 'drone3'):
            self.create_subscription(Odometry, f'/{drone}/ground_truth/odom',
                                     lambda msg, name=drone: self.observe(name, msg), 10)

    def observe(self, drone, msg):
        p = msg.pose.pose.position
        point = np.array([p.x, p.y, p.z])
        self.count[drone] = self.count.get(drone, 0) + 1
        for box in self.boxes:
            if box[1] == 'floor' and p.z < .3:
                continue  # known resting pad; report airborne clearance separately
            key = (drone, box[1])
            value = clearance(point, box)
            if value < self.minimum.get(key, (math.inf, ''))[0]:
                self.minimum[key] = (value, box[0])
        if self.count[drone] % 25 == 0:
            print(json.dumps(dict(drone=drone, sim_time_ns=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec,
                                  truth=point.tolist(), minima={k[1]: v for k, v in self.minimum.items() if k[0] == drone})), flush=True)


def main():
    rclpy.init(args=sys.argv[2:])
    node = Evaluation(sys.argv[1])
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
