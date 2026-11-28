"""Publish one stream of stamped 2D detections per configured UAV camera."""
import argparse
from collections import deque
import json

from PIL import Image
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image as RosImage
from std_msgs.msg import String

from detector import FigureDetector


def convert(message):
    channels = {"rgb8": ("RGB", 3), "bgr8": ("BGR", 3), "rgba8": ("RGBA", 4), "bgra8": ("BGRA", 4)}
    raw, count = channels[message.encoding]
    if not (message.width and message.height and message.step >= message.width * count
            and len(message.data) == message.step * message.height):
        raise ValueError("Invalid camera image dimensions or row stride.")
    return Image.frombytes("RGBA" if count == 4 else "RGB", (message.width, message.height),
                           bytes(message.data), "raw", raw, message.step, 1).convert("RGB")


class Cameras(Node):
    def __init__(self, detector, sources):
        super().__init__("ma52_figure_detector")
        self.detector = detector
        self.pending = {}
        self.order = deque(drone for drone, _, _ in sources)
        self.detection_publishers = {}
        sensor_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        for drone, image, output in sources:
            self.create_subscription(RosImage, image, lambda msg, ref=drone: self.store(ref, msg), sensor_qos)
            self.detection_publishers[drone] = self.create_publisher(String, output, 10)
            self.get_logger().info(f"{drone}: {image} -> {output}")
        self.create_timer(0.005, self.infer)

    def store(self, drone, message):
        self.pending[drone] = message

    def infer(self):
        for _ in range(len(self.order)):
            drone = self.order[0]
            self.order.rotate(-1)
            message = self.pending.pop(drone, None)
            if message is None:
                continue
            try:
                image = convert(message)
            except (KeyError, ValueError) as exc:
                self.get_logger().warning(f"{drone}: dropped unsupported or invalid image: {exc}",
                                          throttle_duration_sec=2.0)
                return
            stamp = message.header.stamp
            result = self.detector.predict(image, image_timestamp_ns=stamp.sec * 10**9 + stamp.nanosec,
                                           drone_id=drone, camera_frame=message.header.frame_id)
            self.detection_publishers[drone].publish(String(data=json.dumps(dict(schema_version=1, **result))))
            return


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--camera", action="append", nargs=3, metavar=("DRONE_ID", "IMAGE_TOPIC", "OUTPUT_TOPIC"),
                        help="Repeat this option once for each independent camera.")
    parser.add_argument("--device", default="auto")
    args = parser.parse_args()
    sources = args.camera or [("drone_0", "/drone_0/image", "/drone_0/detections")]
    if any(len({row[i] for row in sources}) != len(sources) for i in range(3)):
        parser.error("Drone IDs, input topics and output topics must be unique.")
    rclpy.init()
    node = None
    try:
        with FigureDetector(device=args.device) as detector:
            node = Cameras(detector, sources)
            rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if node:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
