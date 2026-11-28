"""Automatic OctoMap file saver triggered upon mission completion.

Watches ``/<drone>/mission_done`` (latched ``std_msgs/msg/Bool``) for all active
drones. Once every drone finishes its route, waits ``settle_time_sec`` (default
8.0 s) so the final keyframes, pose-graph optimization, and any OctoMap replay
settle completely, then saves the 3D OctoMap to disk as a ``.bt`` binary octree.

Uses ``octomap_server / octomap_saver_node`` as primary writer, with a direct
``/octomap_binary`` (``octomap_msgs/srv/GetOctomap``) pure-Python ``.bt`` writer
fallback so the file is guaranteed to be saved cleanly.
"""

import os
from pathlib import Path
import subprocess
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool


def _count_bt_nodes(data_bytes: bytes) -> int:
    """Count total inner + leaf nodes encoded in an OctoMap binary bitstream."""
    if not data_bytes:
        return 0
    # Iterative DFS over 2-byte (8-child x 2-bit) node descriptors:
    # 0b00 = unknown, 0b01 = free leaf, 0b10 = occupied leaf, 0b11 = inner child
    idx = 0
    n_len = len(data_bytes)
    stack = [1]  # root node
    total_nodes = 0
    while stack and idx + 1 < n_len:
        stack.pop()
        total_nodes += 1
        b0 = data_bytes[idx]
        b1 = data_bytes[idx + 1]
        idx += 2
        word = b0 | (b1 << 8)
        inner_children = 0
        for child_i in range(8):
            code = (word >> (2 * child_i)) & 0b11
            if code == 0b11:
                inner_children += 1
            elif code in (0b01, 0b10):
                total_nodes += 1
        for _ in range(inner_children):
            stack.append(1)
    return total_nodes


def _write_bt_from_msg(octomap_msg, out_path: Path) -> int:
    """Write a standard liboctomap .bt file directly from octomap_msgs/msg/Octomap."""
    raw = bytes(int(b) & 0xFF for b in octomap_msg.data)
    num_nodes = _count_bt_nodes(raw)
    tree_id = octomap_msg.id or 'OcTree'
    header = (
        '# Octomap OcTree binary file\n'
        '# (feel free to add / change comments, but leave the first line as it is!)\n'
        '#\n'
        f'id {tree_id}\n'
        f'size {num_nodes}\n'
        f'res {octomap_msg.resolution:.12g}\n'
        'data\n'
    ).encode('ascii')
    out_path.parent.mkdir(parents=True, exist_ok=True)
    with open(out_path, 'wb') as f:
        f.write(header)
        f.write(raw)
    return out_path.stat().st_size


class OctomapAutoSaver(Node):

    def __init__(self):
        super().__init__('octomap_auto_saver')
        raw_drones = str(self.declare_parameter('drones', 'drone1').value)
        self.drones = [d.strip() for d in raw_drones.split(',') if d.strip()]
        raw_path = str(
            self.declare_parameter('save_path', 'octomap_seed261_single.bt').value
        ).strip()
        self.settle_time_sec = float(self.declare_parameter('settle_time_sec', 16.0).value)

        self.save_path = Path(raw_path).expanduser().resolve() if raw_path else None
        self.done_flags = {d: False for d in self.drones}
        self.all_done_wall_t = None
        self.saved = False

        done_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for drone in self.drones:
            self.create_subscription(
                Bool,
                f'/{drone}/mission_done',
                lambda msg, d=drone: self._on_mission_done(d, msg),
                done_qos,
            )

        # Wall-clock timer (0.5 s) so settle countdown works reliably regardless of /clock state
        self.timer = self.create_timer(0.5, self._on_tick)

        if self.save_path is not None:
            self.get_logger().info(
                f'Watching mission completion for {self.drones}; will auto-save OctoMap '
                f'{self.settle_time_sec:.1f} s after finish -> {self.save_path}'
            )

    def _on_mission_done(self, drone: str, msg: Bool):
        if not msg.data or self.done_flags.get(drone, False):
            return
        self.done_flags[drone] = True
        self.get_logger().info(f'Received /{drone}/mission_done = True.')
        if all(self.done_flags.values()) and self.all_done_wall_t is None:
            self.all_done_wall_t = time.monotonic()
            self.get_logger().info(
                f'All missions complete! Waiting {self.settle_time_sec:.1f} s for final '
                f'keyframes, loop closure, and OctoMap updates to settle before saving...'
            )

    def _on_tick(self):
        if self.saved or self.save_path is None or self.all_done_wall_t is None:
            return
        if time.monotonic() - self.all_done_wall_t < self.settle_time_sec:
            return
        self.saved = True
        self._save_octomap()

    def _save_octomap(self):
        assert self.save_path is not None
        self.save_path.parent.mkdir(parents=True, exist_ok=True)
        self.get_logger().info(f'Saving OctoMap to {self.save_path} ...')

        # 1. Primary save via official octomap_saver_node
        cmd = [
            'ros2', 'run', 'octomap_server', 'octomap_saver_node',
            '--ros-args', '-p', f'octomap_path:={self.save_path}',
        ]
        try:
            res = subprocess.run(cmd, capture_output=True, text=True, timeout=25.0, check=False)
            if res.returncode != 0:
                self.get_logger().warn(
                    f'octomap_saver_node exited with {res.returncode}: {res.stderr.strip()}'
                )
        except Exception as exc:
            self.get_logger().warn(f'octomap_saver_node invocation failed: {exc}')

        # 2. Fallback via /octomap_binary service if file wasn't created or is empty
        if not self.save_path.is_file() or self.save_path.stat().st_size == 0:
            self.get_logger().info('Trying direct /octomap_binary service fallback...')
            self._fallback_service_save()

        if self.save_path.is_file() and self.save_path.stat().st_size > 0:
            sz = self.save_path.stat().st_size
            banner = (
                '\n' + '=' * 72 + '\n'
                f'  OCTOMAP SAVED SUCCESSFULLY!\n'
                f'  File: {self.save_path}\n'
                f'  Size: {sz:,} bytes\n'
                f'  You can now stop the simulation/SLAM (Ctrl+C) and upload this file.\n'
                + '=' * 72
            )
            self.get_logger().info(banner)
        else:
            self.get_logger().error(
                f'Failed to save OctoMap to {self.save_path}. You can run manually:\n'
                f'  ros2 run octomap_server octomap_saver_node --ros-args -p octomap_path:={self.save_path}'
            )

    def _fallback_service_save(self):
        try:
            from octomap_msgs.srv import GetOctomap
        except ImportError as exc:
            self.get_logger().error(f'Cannot import octomap_msgs.srv.GetOctomap: {exc}')
            return

        client = self.create_client(GetOctomap, '/octomap_binary')
        if not client.wait_for_service(timeout_sec=5.0):
            self.get_logger().error('/octomap_binary service is not available.')
            return

        fut = client.call_async(GetOctomap.Request())
        deadline = time.monotonic() + 10.0
        while not fut.done() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)

        if fut.done() and fut.result() is not None:
            msg = fut.result().map
            if msg.binary and len(msg.data) > 0:
                _write_bt_from_msg(msg, self.save_path)


def main(args=None):
    rclpy.init(args=args)
    node = OctomapAutoSaver()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
