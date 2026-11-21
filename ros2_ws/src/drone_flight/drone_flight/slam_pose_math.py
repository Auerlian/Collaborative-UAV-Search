"""ROS-independent transform helpers used by the SLAM pose adapter."""

import numpy as np
from scipy.spatial.transform import Rotation


def transform_matrix(translation, quaternion_xyzw):
    """Convert a translation and xyzw quaternion to a homogeneous transform."""
    t = np.asarray(translation, dtype=float)
    q = np.asarray(quaternion_xyzw, dtype=float)
    if t.shape != (3,) or q.shape != (4,) or not np.isfinite(t).all() or not np.isfinite(q).all():
        raise ValueError('transform must contain finite xyz and xyzw values')
    norm = np.linalg.norm(q)
    if norm < 1e-8:
        raise ValueError('transform quaternion has zero norm')
    result = np.eye(4)
    result[:3, :3] = Rotation.from_quat(q / norm).as_matrix()
    result[:3, 3] = t
    return result


def corrected_pose(map_to_odom, odom_to_base):
    """Compose map_T_odom and odom_T_base into map_T_base."""
    a, b = np.asarray(map_to_odom, float), np.asarray(odom_to_base, float)
    if a.shape != (4, 4) or b.shape != (4, 4) or not np.isfinite(a).all() or not np.isfinite(b).all():
        raise ValueError('pose transforms must be finite 4x4 matrices')
    return a @ b


def map_z_from_px4_ned(map_origin_z, local_ned_z):
    """Convert PX4 local NED down-positive z to map-frame up-positive z."""
    values = np.asarray([map_origin_z, local_ned_z], dtype=float)
    if not np.isfinite(values).all():
        raise ValueError('PX4 height and map origin must be finite')
    return float(values[0] - values[1])


def map_xy_from_px4_ned(map_origin_x, map_origin_y, local_north, local_east):
    """Align PX4 NED north/east displacement to a generated ENU map origin."""
    values = np.asarray([map_origin_x, map_origin_y, local_north, local_east], dtype=float)
    if not np.isfinite(values).all():
        raise ValueError('PX4 horizontal position and map origin must be finite')
    # Generated Gazebo worlds declare ENU. PX4 local x is north and local y
    # is east, so map x receives east while map y receives north.
    return float(values[0] + values[3]), float(values[1] + values[2])
