import threading
import unittest

from drone_flight.flight_publisher import altitude_hold_speed, DroneFlight, sim_or_wall_seconds
import numpy as np


class AltitudeHoldTests(unittest.TestCase):
    def test_pulls_back_toward_the_hold_height(self):
        self.assertAlmostEqual(altitude_hold_speed(1.5, 1.4), 0.08)
        self.assertAlmostEqual(altitude_hold_speed(1.5, 1.6), -0.08)

    def test_speed_is_limited(self):
        # tb_mission_3 drone1 drifted to 2.2 m during a hold: come down, at most 0.3 m/s.
        self.assertEqual(altitude_hold_speed(1.5, 2.2), -0.3)
        self.assertEqual(altitude_hold_speed(1.5, 0.2), 0.3)

    def test_no_reference_means_no_correction(self):
        self.assertEqual(altitude_hold_speed(None, 1.0), 0.0)
        self.assertEqual(altitude_hold_speed(1.5, None), 0.0)
        self.assertEqual(altitude_hold_speed(1.5, float('nan')), 0.0)


class ClockTests(unittest.TestCase):
    def test_sim_clock_once_running(self):
        self.assertEqual(sim_or_wall_seconds(12_500_000_000, 9999.0), 12.5)

    def test_wall_clock_before_clock_arrives(self):
        self.assertEqual(sim_or_wall_seconds(0, 9999.0), 9999.0)


class FakeClock:
    def __init__(self):
        self.ns = 0

    def now(self):
        clock = self

        class Now:
            nanoseconds = clock.ns
        return Now()


class PoseAgeTests(unittest.TestCase):
    def setUp(self):
        self.flight = DroneFlight.__new__(DroneFlight)
        self.flight.pose_lock = threading.Lock()
        self.flight.pose_max_age_s = 0.5
        self.clock = FakeClock()
        self.flight.get_clock = lambda: self.clock
        self.flight.get_logger = lambda: type('L', (), {'warning': lambda *a, **k: None})()
        self.coords = (1.0, 0.0, 0.0, 0.0, 2.0, 3.0, 1.4)

    def test_age_is_measured_in_simulation_seconds(self):
        self.clock.ns = 100_000_000_000
        self.flight.latest_pose = (100.0, self.coords)
        self.clock.ns = 100_400_000_000      # 0.4 sim s later, however long that took in wall time
        self.assertEqual(self.flight.get_coords(), self.coords)
        self.clock.ns = 100_600_000_000
        self.assertIsNone(self.flight.get_coords())

    def test_hold_height_tolerates_an_older_pose(self):
        self.flight.latest_pose = (100.0, self.coords)
        self.clock.ns = 101_500_000_000
        self.assertEqual(self.flight.hold_height(), 1.4)
        self.clock.ns = 102_500_000_000
        self.assertIsNone(self.flight.hold_height())

    def test_heartbeat_holds_height_when_hovering(self):
        sent = []
        self.flight.setpoint_lock = threading.Lock()
        self.flight.cmd_v_best, self.flight.cmd_speed = np.zeros(3, dtype=np.float32), 0.0
        self.flight.cmd_yaw, self.flight.cmd_yaw_rate, self.flight.hold_z = 0.0, 0.0, 1.15
        self.flight.publish_offboard_heartbeat = lambda: None
        self.flight.publish_trajectory_setpoint = (
            lambda v, s, yaw, rate: sent.append((v.tolist(), s)))
        self.clock.ns = 100_000_000_000
        self.flight.latest_pose = (100.0, self.coords[:6] + (1.05,))   # 0.1 m under hold height
        self.flight.offboard_heartbeat_timer_callback()
        self.assertEqual(sent[-1][0], [0.0, 0.0, 1.0])
        self.assertAlmostEqual(sent[-1][1], 0.08, places=6)

        self.flight.cmd_v_best = np.array([1.0, 0.0, 0.0], dtype=np.float32)
        self.flight.cmd_speed = 0.5
        self.flight.offboard_heartbeat_timer_callback()
        # Moving: the navigator's command is untouched.
        self.assertEqual(sent[-1], ([1.0, 0.0, 0.0], 0.5))

    def test_heartbeat_descends_above_the_ceiling_whatever_the_command(self):
        sent = []
        self.flight.setpoint_lock = threading.Lock()
        self.flight.cmd_v_best = np.array([1.0, 0.0, 0.0], dtype=np.float32)
        self.flight.cmd_speed, self.flight.cmd_yaw, self.flight.cmd_yaw_rate = 0.3, 0.0, 0.0
        self.flight.hold_z = 1.15
        self.flight.publish_offboard_heartbeat = lambda: None
        self.flight.publish_trajectory_setpoint = (
            lambda v, s, yaw, rate: sent.append((v * s).tolist()))
        self.clock.ns = 100_000_000_000
        self.flight.latest_pose = (100.0, self.coords)   # 1.4 m: rotors 1.7 m, lamps to 1.55 m
        self.flight.offboard_heartbeat_timer_callback()
        self.assertAlmostEqual(sent[-1][0], 0.3, places=5)
        self.assertLess(sent[-1][2], -0.2)

    def test_a_straight_leg_holds_its_height(self):
        # Gazebo deploy 2026-11-24: meant to pass a lamp at 1.10 m, a drone stayed at 1.20 m.
        sent = []
        self.flight.setpoint_lock = threading.Lock()
        self.flight.cmd_v_best = np.array([0.0, 1.0, 0.0], dtype=np.float32)
        self.flight.cmd_speed, self.flight.cmd_yaw, self.flight.cmd_yaw_rate = 0.3, 0.0, 0.0
        self.flight.hold_z, self.flight.leg_axis = 1.10, (0.0, 1.0)
        self.flight.publish_offboard_heartbeat = lambda: None
        self.flight.publish_trajectory_setpoint = (
            lambda v, s, yaw, rate: sent.append((v * s).tolist()))
        self.clock.ns = 100_000_000_000
        self.flight.latest_pose = (100.0, self.coords[:6] + (1.19,))
        self.flight.offboard_heartbeat_timer_callback()
        self.assertAlmostEqual(sent[-1][1], 0.3, places=5)
        self.assertLess(sent[-1][2], -0.05)          # descending to 1.10 m while it flies on
        self.flight.leg_axis = None                  # 3D-VFH legs keep their own vertical choice
        self.flight.offboard_heartbeat_timer_callback()
        self.assertAlmostEqual(sent[-1][2], 0.0, places=5)

    def test_a_hovering_drone_holds_the_spot_where_it_stopped(self):
        # Gazebo deploy 2026-11-24: holding zero velocity, a drone drifted 1.2 m into a teammate.
        sent = []
        self.flight.setpoint_lock = threading.Lock()
        self.flight.cmd_v_best, self.flight.cmd_speed = np.zeros(3, dtype=np.float32), 0.0
        self.flight.cmd_yaw, self.flight.cmd_yaw_rate, self.flight.hold_z = 0.0, 0.0, 1.15
        self.flight.hold_xy = None
        self.flight.publish_offboard_heartbeat = lambda: None
        self.flight.publish_trajectory_setpoint = (
            lambda v, s, yaw, rate: sent.append((v * s).tolist()))
        self.clock.ns = 100_000_000_000
        self.flight.latest_pose = (100.0, self.coords[:6] + (1.15,))   # stops at (2.0, 3.0)
        self.flight.offboard_heartbeat_timer_callback()
        self.assertEqual(self.flight.hold_xy, (2.0, 3.0))
        self.assertAlmostEqual(np.linalg.norm(sent[-1]), 0.0, places=6)
        self.flight.latest_pose = (100.0, self.coords[:4] + (2.2, 3.0, 1.15))   # drifted east
        self.flight.offboard_heartbeat_timer_callback()
        self.assertLess(sent[-1][0], -0.1)                          # pulled back west
        self.flight.cmd_v_best = np.array([1.0, 0.0, 0.0], dtype=np.float32)
        self.flight.cmd_speed = 0.5
        self.flight.offboard_heartbeat_timer_callback()
        self.assertIsNone(self.flight.hold_xy)                      # moving: a new spot next time


if __name__ == '__main__':
    unittest.main()
