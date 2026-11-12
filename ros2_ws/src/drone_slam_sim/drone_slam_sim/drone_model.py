"""SDF description of the simulated drone, generated per drone name.

The model is generated in Python (not a static .sdf file) because every
topic and frame name has to contain the drone's name. That is what lets you
spawn drone1, drone2 and drone3 in Phase 4 without copying files.

What the drone is
-----------------
* A single rigid body with gravity disabled, moved by Gazebo's
  ``VelocityControl`` system: it follows the commanded body-frame linear
  velocity (x, y, z) and yaw rate exactly. It never tilts. This is a
  *kinematic* drone. Flight dynamics are not part of this project, and this
  keeps the motion clean and repeatable.
* A 32-channel spinning LiDAR (Ouster OS1-32-like): 1024 x 32 points, 10 Hz,
  +/-22.5 deg vertical FOV, 1 cm Gaussian range noise.
* An IMU at 500 Hz with realistic noise and bias.
* Ground truth: ``OdometryPublisher`` gives the true world pose. Use it only
  for evaluation and for the mission controller, never in your SLAM code.

Frames (match these with static TFs, see launch file)::

    <name>/base_link  (model origin, body frame, x forward, z up)
      +-- <name>/lidar_link   at (0, 0, LIDAR_OFFSET_Z)
      +-- <name>/imu_link     at (0, 0, 0)
"""

import math

LIDAR_OFFSET_Z = 0.10     # lidar origin above base_link [m]
SPAWN_HEIGHT = 0.08       # base_link height when resting on the floor [m]


def _imu_noise(stddev: float, bias_mean: float, bias_stddev: float) -> str:
    return (f'<noise type="gaussian"><mean>0</mean><stddev>{stddev}</stddev>'
            f'<bias_mean>{bias_mean}</bias_mean><bias_stddev>{bias_stddev}</bias_stddev></noise>')


def drone_sdf(name: str,
              lidar_channels: int = 32,
              lidar_samples: int = 1024,
              lidar_rate: float = 10.0,
              lidar_vfov_deg: float = 45.0,
              lidar_min_range: float = 0.5,
              lidar_max_range: float = 40.0,
              lidar_noise_stddev: float = 0.01,
              imu_rate: float = 500.0) -> str:
    """Return the SDF string for one drone called ``name``."""
    # Avoid a duplicated ray at +pi / -pi.
    h_max = math.pi - 2.0 * math.pi / lidar_samples
    v_half = math.radians(lidar_vfov_deg) / 2.0

    gyro = _imu_noise(2.0e-4, 7.5e-6, 8.0e-7)
    accel = _imu_noise(1.7e-2, 0.1, 1.0e-3)

    # Visual-only arm/rotor layout. Everything stays within ~0.35 m of the
    # lidar, i.e. inside lidar_min_range, so the drone never scans itself.
    arm_r = 0.177
    rotors = ''.join(
        f'''
      <visual name="rotor_{i}">
        <pose>{sx * arm_r} {sy * arm_r} 0.03 0 0 0</pose>
        <geometry><cylinder><radius>0.09</radius><length>0.01</length></cylinder></geometry>
        <material><ambient>0.1 0.1 0.1 1</ambient><diffuse>0.1 0.1 0.1 1</diffuse></material>
      </visual>'''
        for i, (sx, sy) in enumerate([(1, 1), (1, -1), (-1, 1), (-1, -1)]))

    return f'''<?xml version="1.0"?>
<sdf version="1.9">
  <model name="{name}">
    <static>false</static>
    <link name="base_link">
      <gravity>false</gravity>
      <inertial>
        <mass>1.5</mass>
        <inertia>
          <ixx>0.029</ixx><ixy>0</ixy><ixz>0</ixz>
          <iyy>0.029</iyy><iyz>0</iyz><izz>0.055</izz>
        </inertia>
      </inertial>

      <collision name="body_collision">
        <geometry><box><size>0.45 0.45 0.15</size></box></geometry>
      </collision>

      <visual name="body">
        <geometry><box><size>0.25 0.25 0.08</size></box></geometry>
        <material><ambient>0.9 0.4 0.1 1</ambient><diffuse>0.9 0.4 0.1 1</diffuse></material>
      </visual>
      <visual name="arm_a">
        <pose>0 0 0.02 0 0 0.7854</pose>
        <geometry><box><size>0.50 0.03 0.02</size></box></geometry>
      </visual>
      <visual name="arm_b">
        <pose>0 0 0.02 0 0 -0.7854</pose>
        <geometry><box><size>0.50 0.03 0.02</size></box></geometry>
      </visual>{rotors}
      <visual name="lidar_puck">
        <pose>0 0 {LIDAR_OFFSET_Z - 0.03} 0 0 0</pose>
        <geometry><cylinder><radius>0.04</radius><length>0.06</length></cylinder></geometry>
        <material><ambient>0.2 0.2 0.2 1</ambient><diffuse>0.2 0.2 0.2 1</diffuse></material>
      </visual>

      <sensor name="lidar" type="gpu_lidar">
        <pose>0 0 {LIDAR_OFFSET_Z} 0 0 0</pose>
        <topic>/{name}/lidar</topic>
        <gz_frame_id>{name}/lidar_link</gz_frame_id>
        <update_rate>{lidar_rate}</update_rate>
        <always_on>true</always_on>
        <visualize>false</visualize>
        <lidar>
          <scan>
            <horizontal>
              <samples>{lidar_samples}</samples>
              <resolution>1</resolution>
              <min_angle>{-math.pi:.6f}</min_angle>
              <max_angle>{h_max:.6f}</max_angle>
            </horizontal>
            <vertical>
              <samples>{lidar_channels}</samples>
              <resolution>1</resolution>
              <min_angle>{-v_half:.6f}</min_angle>
              <max_angle>{v_half:.6f}</max_angle>
            </vertical>
          </scan>
          <range>
            <min>{lidar_min_range}</min>
            <max>{lidar_max_range}</max>
            <resolution>0.01</resolution>
          </range>
          <noise>
            <type>gaussian</type>
            <mean>0.0</mean>
            <stddev>{lidar_noise_stddev}</stddev>
          </noise>
        </lidar>
      </sensor>

      <sensor name="imu" type="imu">
        <pose>0 0 0 0 0 0</pose>
        <topic>/{name}/imu</topic>
        <gz_frame_id>{name}/imu_link</gz_frame_id>
        <update_rate>{imu_rate}</update_rate>
        <always_on>true</always_on>
        <imu>
          <angular_velocity>
            <x>{gyro}</x><y>{gyro}</y><z>{gyro}</z>
          </angular_velocity>
          <linear_acceleration>
            <x>{accel}</x><y>{accel}</y><z>{accel}</z>
          </linear_acceleration>
        </imu>
      </sensor>
    </link>

    <!-- Body-frame velocity commands on gz topic /model/{name}/cmd_vel -->
    <plugin filename="gz-sim-velocity-control-system"
            name="gz::sim::systems::VelocityControl"/>

    <!-- Ground-truth pose in the world frame on gz topic /model/{name}/odometry -->
    <plugin filename="gz-sim-odometry-publisher-system"
            name="gz::sim::systems::OdometryPublisher">
      <odom_frame>world</odom_frame>
      <robot_base_frame>{name}/base_link</robot_base_frame>
      <odom_publish_frequency>50</odom_publish_frequency>
      <odom_topic>/model/{name}/odometry</odom_topic>
      <dimensions>3</dimensions>
    </plugin>
  </model>
</sdf>
'''
