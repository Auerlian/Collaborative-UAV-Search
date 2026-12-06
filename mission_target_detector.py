"""The team's chameleon YOLO detector on the drones' cameras, for Mission Control's final demo.

Run with the inference environment (it has ultralytics and torch, and ROS through the system site packages):

    mission_planner_handoff/.venv-yolo/bin/python mission_target_detector.py --drones 3

Takes the newest frame of each drone in turn (/drone_<n>/image), at most --fps frames a second in all, and
publishes every result, empty ones too, as JSON on /mission_live/detections:
    {"drone": "drone1", "stamp": <sim s>, "w": 640, "h": 480, "infer_ms": 210, "boxes": [{"x1", "y1", "x2", "y2",
     "confidence"}]}
mission_live_feed.py places the boxes on the map and counts the targets found. On this CPU each frame takes a
few hundred milliseconds and slows the simulation; --fps sets the trade-off.
"""
from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import threading
import time

import numpy as np

ROOT = Path(__file__).resolve().parent
WEIGHTS = ROOT / 'mission_planner_handoff' / 'model_weights' / 'chameleon_best.pt'


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--drones', type=int, default=3)
    parser.add_argument('--weights', default=str(WEIGHTS))
    parser.add_argument('--conf', type=float, default=0.35)
    parser.add_argument('--imgsz', type=int, default=480)
    parser.add_argument('--fps', type=float, default=3.0, help='frames a second over all drones')
    parser.add_argument('--threads', type=int, default=2)
    args = parser.parse_args(argv)

    os.environ.setdefault('YOLO_CONFIG_DIR', str(ROOT / 'mission_planner_handoff' / '.venv-yolo' / 'ultralytics_config'))
    import torch
    from ultralytics import YOLO
    import rclpy
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image
    from std_msgs.msg import String

    torch.set_num_threads(max(1, args.threads))
    model = YOLO(args.weights)
    names = getattr(model, 'names', {}) or {}
    if len(names) != 1:
        raise SystemExit(f'expected the single-class chameleon detector, got classes {names}')

    rclpy.init()
    node = Node('mission_target_detector',
                parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)])
    pub = node.create_publisher(String, '/mission_live/detections', 10)
    drones = [f'drone{n + 1}' for n in range(args.drones)]
    latest, lock = {}, threading.Lock()

    def on_image(msg, name):
        with lock:
            latest[name] = msg

    for n, name in enumerate(drones, start=1):
        node.create_subscription(Image, f'/drone_{n}/image', lambda m, name=name: on_image(m, name),
                                 qos_profile_sensor_data)
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    node.get_logger().info(f'chameleon detector on {", ".join(drones)}: {args.weights}, conf {args.conf}, '
                           f'imgsz {args.imgsz}, {args.fps} frames/s in all')
    done = {}
    turn = 0
    try:
        while rclpy.ok():
            started = time.monotonic()
            name = drones[turn % len(drones)]
            turn += 1
            with lock:
                msg = latest.get(name)
            stamp = (msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9) if msg is not None else None
            if msg is None or done.get(name) == stamp or msg.encoding not in ('rgb8', 'bgr8'):
                time.sleep(0.02)
                continue
            done[name] = stamp
            frame = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width * 3]
            frame = frame.reshape(msg.height, msg.width, 3)
            if msg.encoding == 'rgb8':
                frame = np.ascontiguousarray(frame[:, :, ::-1])     # ultralytics expects BGR arrays
            t0 = time.monotonic()
            result = model.predict(frame, imgsz=args.imgsz, conf=args.conf, verbose=False, save=False)[0]
            boxes = []
            for xyxy, conf in zip(result.boxes.xyxy.tolist(), result.boxes.conf.tolist()):
                x1, y1, x2, y2 = (float(v) for v in xyxy)
                boxes.append({'x1': round(x1, 1), 'y1': round(y1, 1), 'x2': round(x2, 1), 'y2': round(y2, 1),
                              'confidence': round(float(conf), 3)})
            pub.publish(String(data=json.dumps({'drone': name, 'stamp': round(stamp, 3), 'w': msg.width,
                                                'h': msg.height, 'infer_ms': round((time.monotonic() - t0) * 1000),
                                                'boxes': boxes})))
            wait = 1.0 / max(args.fps, 0.1) - (time.monotonic() - started)
            if wait > 0:
                time.sleep(wait)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
