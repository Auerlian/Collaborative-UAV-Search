import tempfile
import unittest
from pathlib import Path

import generate_world as gw
from px4_demo.launch_generated_slam import launch_command, spawn_arguments


class GeneratedSlamLaunchTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.world = Path(self.temp.name) / "world.sdf"
        generated = gw.generate(31415, gw.Settings(), False)
        tree = gw.build_sdf(*generated[:8], gw.Settings(), "generated_world")
        tree.write(self.world, encoding="unicode")

    def tearDown(self):
        self.temp.cleanup()

    def test_extracts_each_exact_spawn_and_only_launches_requested_drones(self):
        one = spawn_arguments(self.world, 1)
        three = spawn_arguments(self.world, 3)
        self.assertEqual(len(one), 1)
        self.assertEqual(len(three), 3)
        self.assertEqual(one[0], three[0])
        command = launch_command(self.world, 3, True)
        self.assertIn("drones:=drone1,drone2,drone3", command)
        self.assertIn("px4_height_fusion:=true", command)
        self.assertEqual(sum(item.startswith("drone") and "_spawn:=" in item for item in command), 3)

    def test_rejects_non_generated_world_and_invalid_count(self):
        bad = Path(self.temp.name) / "other.sdf"
        bad.write_text('<sdf><world name="not_generated"/></sdf>')
        with self.assertRaisesRegex(ValueError, "generated_world"):
            spawn_arguments(bad, 1)
        with self.assertRaisesRegex(ValueError, "1 or 3"):
            spawn_arguments(self.world, 2)


if __name__ == "__main__":
    unittest.main()
