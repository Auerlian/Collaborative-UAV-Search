import tempfile
import unittest
from pathlib import Path
from xml.etree import ElementTree as ET

from px4_demo.start import (ROOT, autostart_id, bridge_topics, ensure_px4_world_systems,
                            make_world, resolve_xrce_agent, apply_px4_sitl_clock_defaults)


class Px4FleetLauncherTests(unittest.TestCase):
    def test_three_px4_models_keep_sensor_links_and_unique_names(self):
        tree = make_world(ROOT / 'drone.sdf', 3, base_idx=1)
        world = tree.getroot().find('world')
        models = {model.get('name'): model for model in world.findall('model')}
        self.assertEqual({f'drone_{i}' for i in (1, 2, 3)},
                         {name for name in models if name.startswith('drone_')})
        for i in (1, 2, 3):
            xml = ET.tostring(models[f'drone_{i}'], encoding='unicode')
            self.assertIn('model://gimbal', xml)
            self.assertIn('lidar_3d', xml)
            self.assertIn(f'drone{i}/lidar_link', xml)

    def test_three_sensor_bridges_are_partitioned_by_vehicle(self):
        args = bridge_topics(3, base_idx=1)
        for i in (1, 2, 3):
            self.assertTrue(any(f'/world/team_room/model/drone_{i}/link/camera_link/sensor/camera/image'
                                in value and f':=/drone_{i}/image' in value for value in args))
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
        self.assertTrue(any('/world/generated_world/model/drone_2/link/camera_link/sensor/camera/image'
                            in value for value in args))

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


if __name__ == '__main__':
    unittest.main()
