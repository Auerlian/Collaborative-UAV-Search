import unittest

from drone_flight.flight_publisher import command_target_system, needs_arm_retry
from px4_msgs.msg import VehicleStatus

ARMED = VehicleStatus.ARMING_STATE_ARMED
DISARMED = VehicleStatus.ARMING_STATE_DISARMED
OFFBOARD = VehicleStatus.NAVIGATION_STATE_OFFBOARD
LOITER = VehicleStatus.NAVIGATION_STATE_AUTO_LOITER


class CommandTargetTests(unittest.TestCase):
    def test_follows_the_system_id_px4_reports(self):
        # SITL instance 1 (drone2) is system 2: a fixed target of 1 was silently ignored.
        self.assertEqual(command_target_system(0, 2), 2)
        self.assertEqual(command_target_system(0, 3), 3)

    def test_configured_id_wins(self):
        self.assertEqual(command_target_system(5, 2), 5)

    def test_falls_back_to_one_before_any_status(self):
        self.assertEqual(command_target_system(0, None), 1)
        self.assertEqual(command_target_system(0, 0), 1)


class ArmRetryTests(unittest.TestCase):
    def test_first_command_after_ten_setpoints(self):
        self.assertFalse(needs_arm_retry(9, DISARMED, LOITER))
        self.assertTrue(needs_arm_retry(10, DISARMED, LOITER))

    def test_retries_once_a_second_until_armed_in_offboard(self):
        self.assertFalse(needs_arm_retry(15, DISARMED, LOITER))
        self.assertTrue(needs_arm_retry(20, DISARMED, LOITER))
        self.assertTrue(needs_arm_retry(30, ARMED, LOITER))
        self.assertTrue(needs_arm_retry(40, DISARMED, OFFBOARD))

    def test_no_commands_once_armed_in_offboard(self):
        self.assertFalse(needs_arm_retry(10, ARMED, OFFBOARD))
        self.assertFalse(needs_arm_retry(50, ARMED, OFFBOARD))


if __name__ == '__main__':
    unittest.main()
