"""Everything the manual baseline uses from the rest of the repository, in one place.

If the repository is reorganised, this is the only file here that needs to follow. The shared pieces are shared on
purpose: the baseline must judge crashes and target range exactly as the autonomous mission does.
"""
from __future__ import annotations

from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
REPO = HERE.parent
if str(REPO) not in sys.path:
    sys.path.insert(0, str(REPO))

# Shared with the autonomous mission, so both are scored the same way.
from mission_flight import CrashWatch                                # noqa: E402  crash rule
from target_map import TARGET_HEIGHT_M, TARGET_MAX_RANGE_M           # noqa: E402  target size, detector range

# Simulation infrastructure.
START = REPO / 'start.py'                          # Gazebo, PX4 and the ROS bridge (uses its --lidar minimal)
GENERATE_WORLD = REPO / 'generate_world.py'        # the world generator
DRONE_MODEL = REPO / 'drones' / 'drone_1.sdf'      # drone_1 with its rgbcam; the check camera is added to a copy
USED_SEEDS = REPO / 'used_seeds.txt'               # seeds that made the detector's training images
ROS_SETUP = Path('/opt/ros/jazzy/setup.bash')
WORKSPACE_SETUP = REPO / 'ros2_ws' / 'install' / 'setup.bash'   # px4_msgs and the rest, built by setup_env.py


def px4_dir() -> Path:
    """The PX4-Autopilot checkout, found as start.py finds it."""
    import setup_env
    return setup_env.locate_px4_dir()


__all__ = ['CrashWatch', 'TARGET_HEIGHT_M', 'TARGET_MAX_RANGE_M', 'HERE', 'REPO', 'START', 'GENERATE_WORLD',
           'DRONE_MODEL', 'USED_SEEDS', 'ROS_SETUP', 'WORKSPACE_SETUP', 'px4_dir']
