import tempfile
import unittest
from pathlib import Path
from xml.etree import ElementTree as ET

from px4_demo.start import (ROOT, autostart_id, bridge_topics, ensure_px4_world_systems,
                            make_world, resolve_xrce_agent, apply_px4_sitl_clock_defaults, stop_all)


class Px4FleetLauncherTests(unittest.TestCase):
    def test_three_px4_models_keep_sensor_links_and_unique_names(self):
        tree = make_world(ROOT / 'drone.sdf', 3, base_idx=1)
        world = tree.getroot().find('world')
        models = {model.get('name'): model for model in world.findall('model')}
        self.assertEqual({f'drone_{i}' for i in (1, 2, 3)},
                         {name for name in models if name.startswith('drone_')})
        for i in (1, 2, 3):
            xml = ET.tostring(models[f'drone_{i}'], encoding='unicode')
            self.assertNotIn('model://gimbal', xml)
            self.assertIn('rgbcam', xml)
            self.assertIn('lidar_3d', xml)
            self.assertIn(f'drone{i}/lidar_link', xml)

    def test_each_drone_has_fans_fixed_room_search_camera(self):
        # Same sensor as Fan's planner drone, so GeneratedRegionMap models the PX4 camera exactly; it replaces
        # the 1280x720 @ 30 Hz gimbal camera that made three drones too slow on the lab VM (2026-11-22).
        fan = ET.parse(ROOT.parent / 'mission_planner_handoff/current_others/runtime_project/drone.sdf').find(
            ".//sensor[@name='rgbcam']")
        tree = make_world(ROOT / 'drone.sdf', 3, base_idx=1)
        for i in (1, 2, 3):
            model = tree.getroot().find(f"world/model[@name='drone_{i}']")
            cams = model.findall(".//sensor[@type='camera']")
            self.assertEqual([c.get('name') for c in cams], ['rgbcam'])
            cam = cams[0]
            for path in ('pose', 'update_rate', 'camera/horizontal_fov', 'camera/image/width',
                         'camera/image/height', 'camera/clip/near', 'camera/clip/far'):
                self.assertEqual(cam.findtext(path), fan.findtext(path), path)
            self.assertEqual(cam.findtext('topic'), f'/drone_{i}/image')
            self.assertEqual(cam.findtext('camera/camera_info_topic'), f'/drone_{i}/camera_info')
            self.assertEqual(cam.findtext('camera/optical_frame_id'), f'drone_{i}/camera_optical_frame')

    def test_three_sensor_bridges_are_partitioned_by_vehicle(self):
        args = bridge_topics(3, base_idx=1)
        for i in (1, 2, 3):
            self.assertIn(f'/drone_{i}/image@sensor_msgs/msg/Image[gz.msgs.Image', args)
            self.assertIn(f'/drone_{i}/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo', args)
            self.assertIn(f'/drone{i}/points', ' '.join(args))

    def test_generated_world_spawns_and_bridge_use_declared_world_name(self):
        with tempfile.TemporaryDirectory() as temporary:
            source = Path(temporary) / 'generated.sdf'
            source.write_text('''<sdf version="1.9"><world name="generated_world">
              <frame name="drone_spawn_0"><pose>1 2 .06 0 0 .5</pose></frame>
              <frame name="drone_spawn_1"><pose>3 4 .06 0 0 1</pose></frame>
              <frame name="drone_spawn_2"><pose>5 6 .06 0 0 1.5</pose></frame>
            </world></sdf>''')
            tree = make_world(ROOT / 'drone.sdf', 3, base_idx=1, source_world=source)
            models = {model.get('name'): model for model in tree.getroot().find('world').findall('model')}
            self.assertEqual(models['drone_1'].findtext('pose'), '1 2 .06 0 0 .5')
            self.assertEqual(models['drone_3'].findtext('pose'), '5 6 .06 0 0 1.5')
        args = bridge_topics(3, base_idx=1, world_name='generated_world')
        self.assertIn('/drone_2/image@sensor_msgs/msg/Image[gz.msgs.Image', args)

    def test_generated_world_adds_px4_sensor_systems_and_gps_origin(self):
        with tempfile.TemporaryDirectory() as temporary:
            source = Path(temporary) / 'generated.sdf'
            source.write_text('<sdf version="1.9"><world name="generated_world">'
                              '<frame name="drone_spawn_0"><pose>0 0 .06 0 0 0</pose></frame>'
                              '<plugin filename="gz-sim-physics-system" '
                              'name="gz::sim::systems::Physics"/>'
                              '<plugin filename="gz-sim-scene-broadcaster-system" '
                              'name="gz::sim::systems::SceneBroadcaster"/>'
                              '<plugin filename="gz-sim-sensors-system" '
                              'name="gz::sim::systems::Sensors"/></world></sdf>')
            world = make_world(ROOT / 'drone.sdf', 1, base_idx=1, source_world=source).getroot().find('world')

        names = [plugin.get('name') for plugin in world.findall('plugin')]
        for system in ('Imu', 'AirPressure', 'Magnetometer', 'NavSat', 'Contact'):
            with self.subTest(system=system):
                self.assertEqual(names.count(f'gz::sim::systems::{system}'), 1)
        self.assertIsNotNone(world.find('spherical_coordinates'))
        self.assertEqual(world.findtext('spherical_coordinates/world_frame_orientation'), 'ENU')
        self.assertEqual(world.findtext('magnetic_field'), '6e-06 2.3e-05 -4.2e-05')

    def test_existing_px4_world_systems_are_not_duplicated(self):
        tree = ET.parse(ROOT / 'test_room.sdf')
        world = tree.getroot().find('world')
        names_before = [plugin.get('name') for plugin in world.findall('plugin')]
        ensure_px4_world_systems(world)
        names = [plugin.get('name') for plugin in world.findall('plugin')]
        for system in ('Imu', 'AirPressure', 'Magnetometer', 'NavSat', 'Contact'):
            with self.subTest(system=system):
                self.assertEqual(names.count(f'gz::sim::systems::{system}'), 1)
                self.assertEqual(names.count(f'gz::sim::systems::{system}'),
                                 names_before.count(f'gz::sim::systems::{system}'))

    def test_generated_world_preserves_custom_magnetic_field(self):
        with tempfile.TemporaryDirectory() as temporary:
            source = Path(temporary) / 'generated.sdf'
            source.write_text('<sdf version="1.9"><world name="generated_world">'
                              '<magnetic_field>1e-06 2e-06 3e-06</magnetic_field>'
                              '</world></sdf>')
            world = make_world(ROOT / 'drone.sdf', 0, base_idx=1, source_world=source).getroot().find('world')
        self.assertEqual(world.findall('magnetic_field'), [world.find('magnetic_field')])
        self.assertEqual(world.findtext('magnetic_field'), '1e-06 2e-06 3e-06')

    def test_px4_magnetometer_uses_gauss_units(self):
        with tempfile.TemporaryDirectory() as temporary:
            source = Path(temporary) / 'generated.sdf'
            source.write_text('<sdf version="1.9"><world name="generated_world">'
                              '<frame name="drone_spawn_0"><pose>0 0 .06 0 0 0</pose></frame>'
                              '</world></sdf>')
            world = make_world(ROOT / 'drone.sdf', 1, base_idx=1,
                               source_world=source).getroot().find('world')
        magnetometer = next(plugin for plugin in world.findall('plugin')
                            if plugin.get('name') == 'gz::sim::systems::Magnetometer')
        self.assertEqual(magnetometer.findtext('use_units_gauss'), 'true')

    def test_existing_magnetometer_system_is_switched_to_gauss(self):
        # 2026-11-22 VM ULog: in the test room |B| was ~0.0001 (tesla) against PX4's 0.48 G reference,
        # so PX4 refused to arm with "Strong magnetic interference". test_room.sdf declares the plugin
        # with use_units_gauss=false; PX4's gz bridge reads gauss.
        source = ET.parse(ROOT / 'test_room.sdf').getroot().find("world/plugin[@name='gz::sim::systems::Magnetometer']")
        self.assertEqual(source.findtext('use_units_gauss'), 'false')
        world = make_world(ROOT / 'drone.sdf', 1, base_idx=1).getroot().find('world')
        plugins = world.findall("plugin[@name='gz::sim::systems::Magnetometer']")
        self.assertEqual(len(plugins), 1)
        # Same settings as the plugin inserted into generated worlds (validated: inclination +63.2 deg).
        self.assertEqual([(c.tag, c.text) for c in plugins[0]], [('use_units_gauss', 'true')])
        self.assertEqual(source.findtext('use_earth_frame_ned'), 'false')  # what the room declared

    def test_light_lidar_profile_for_machines_without_a_gpu(self):
        # 2026-11-22 lab VM (llvmpipe): the full 512x64 lidar rendered at 0.5-1.2 Hz and drone_flight
        # rejected every goal; 256x16 at 5 Hz measured 4.1 Hz with the same SLAM stack.
        def lidar(tree, name):
            sensor = tree.getroot().find(f"world/model[@name='{name}']").find(".//sensor[@name='lidar_3d']")
            return (sensor.findtext('lidar/scan/horizontal/samples'), sensor.findtext('lidar/scan/vertical/samples'),
                    sensor.findtext('update_rate'), sensor.findtext('lidar/range/max'))
        full = make_world(ROOT / 'drone.sdf', 3, base_idx=1)
        light = make_world(ROOT / 'drone.sdf', 3, base_idx=1, lidar='light')
        def camera_rate(tree, name):
            return tree.getroot().find(f"world/model[@name='{name}']").find(".//sensor[@name='rgbcam']").findtext('update_rate')
        for name in ('drone_1', 'drone_2', 'drone_3'):
            self.assertEqual(lidar(full, name), ('512', '64', '10', '15.0'))
            self.assertEqual(lidar(light, name), ('256', '16', '5', '15.0'))
            self.assertEqual((camera_rate(full, name), camera_rate(light, name)), ('5', '2'))
        with self.assertRaisesRegex(ValueError, 'unknown lidar profile'):
            make_world(ROOT / 'drone.sdf', 1, base_idx=1, lidar='tiny')

    def test_default_test_room_uses_default_spawns(self):
        # 2026-11-22 VM: --world defaults to test_room.sdf, so the PX4 card always failed with
        # "World is missing drone_spawn_0"; the fixed room has no spawn frames by design.
        from px4_demo.start import spawn_source
        self.assertIsNone(spawn_source(ROOT / 'test_room.sdf'))
        world = make_world(ROOT / 'drone.sdf', 1, base_idx=1,
                           source_world=spawn_source(ROOT / 'test_room.sdf')).getroot().find('world')
        self.assertEqual(world.find("model[@name='drone_1']").findtext('pose'), '1.5 2.0 0.06 0 0 0')
        other = Path('/tmp/generated.sdf')
        self.assertEqual(spawn_source(other), other)

    def test_generated_world_requires_each_requested_spawn(self):
        with tempfile.TemporaryDirectory() as temporary:
            source = Path(temporary) / 'generated.sdf'
            source.write_text('<sdf version="1.9"><world name="generated_world"/></sdf>')
            with self.assertRaisesRegex(ValueError, 'drone_spawn_0'):
                make_world(ROOT / 'drone.sdf', 1, base_idx=1, source_world=source)

    def test_airframe_id_is_read_from_px4_checkout(self):
        with tempfile.TemporaryDirectory() as temporary:
            folder = Path(temporary) / 'ROMFS/px4fmu_common/init.d-posix/airframes'
            folder.mkdir(parents=True)
            (folder / '4019_gz_x500_gimbal').write_text('# airframe')
            self.assertEqual(autostart_id(Path(temporary), 'gz_x500_gimbal'), '4019')

    def test_xrce_agent_explicit_path_must_be_executable(self):
        with tempfile.TemporaryDirectory() as temporary:
            agent = Path(temporary) / 'MicroXRCEAgent'
            agent.write_text('#!/bin/sh\nexit 0\n')
            agent.chmod(0o755)
            self.assertEqual(resolve_xrce_agent(agent), agent.resolve())
            agent.chmod(0o644)
            with self.assertRaisesRegex(ValueError, 'not executable'):
                resolve_xrce_agent(agent)

    def test_px4_sitl_uses_sim_clock_and_preserves_explicit_sync_override(self):
        environment = {}
        apply_px4_sitl_clock_defaults(environment)
        self.assertEqual(environment['PX4_PARAM_UXRCE_DDS_SYNCT'], '0')
        environment['PX4_PARAM_UXRCE_DDS_SYNCT'] = '1'
        apply_px4_sitl_clock_defaults(environment)
        self.assertEqual(environment['PX4_PARAM_UXRCE_DDS_SYNCT'], '1')


class Px4ShutdownTests(unittest.TestCase):
    def test_processes_are_stopped_together_and_stubborn_ones_killed(self):
        import subprocess
        import sys
        import time
        stubborn = 'import signal, time\nsignal.signal(signal.SIGTERM, signal.SIG_IGN)\nwhile True: time.sleep(0.05)\n'
        polite = 'import time\nwhile True: time.sleep(0.05)\n'
        processes = [subprocess.Popen([sys.executable, '-c', code], start_new_session=True)
                     for code in (polite, stubborn, polite, stubborn)]
        time.sleep(0.5)  # let the stubborn ones install their handler
        started = time.monotonic()
        stop_all(processes, grace_s=1.0)
        elapsed = time.monotonic() - started
        self.assertTrue(all(p.poll() is not None for p in processes))
        self.assertLess(elapsed, 3.0)  # one shared grace period, not one per process


if __name__ == '__main__':
    unittest.main()
