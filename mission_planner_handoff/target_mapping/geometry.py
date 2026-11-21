"""Camera geometry, column-vector conventions: world_T_optical maps optical into world."""
import math
import numpy as np
import cv2
from scipy.spatial.transform import Rotation

# ROS optical x right, y down, z forward expressed in FLU base coordinates.
BASE_R_OPTICAL = np.array([[0.,0.,1.],[-1.,0.,0.],[0.,-1.,0.]])

def quaternion_matrix(q):
    q = np.asarray(q, dtype=float)
    if not np.all(np.isfinite(q)) or np.linalg.norm(q) < 1e-8:
        raise ValueError('invalid quaternion')
    x,y,z,w = q / np.linalg.norm(q)
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])

def camera_pose(base_position, quaternion, offset=(0.2,0,-0.02), mount_rpy=(0.,0.,0.)):
    r = quaternion_matrix(quaternion)
    mount = Rotation.from_euler('xyz', mount_rpy).as_matrix()
    return np.asarray(base_position)+r@offset, r@mount@BASE_R_OPTICAL

def ray(pixel, k, r_world_camera):
    d = r_world_camera @ np.linalg.solve(np.asarray(k).reshape(3,3), [pixel[0],pixel[1],1.])
    return d / np.linalg.norm(d)

def project(point, origin, rotation, k):
    pc = rotation.T @ (np.asarray(point)-origin)
    if pc[2] <= 0: raise ValueError('point behind camera')
    v = np.asarray(k).reshape(3,3) @ pc
    return v[:2]/v[2]

def plane_intersection(pixel, origin, rotation, k, height, contact_verified=False):
    if not contact_verified: raise ValueError('plane contact not verified')
    d=ray(pixel,k,rotation)
    if abs(d[2]) < 0.02: raise ValueError('ray parallel to plane')
    t=(height-origin[2])/d[2]
    if t <= 0: raise ValueError('plane behind camera')
    return origin+t*d

def triangulate(p1,p2,c1,r1,c2,r2,k,cfg):
    base=np.linalg.norm(c2-c1)
    if base < cfg['min_baseline_m']: raise ValueError('insufficient baseline')
    d1,d2=ray(p1,k,r1),ray(p2,k,r2)
    angle=math.degrees(math.acos(np.clip(d1@d2,-1,1)))
    if angle < cfg['min_parallax_deg']: raise ValueError('insufficient parallax')
    k=np.asarray(k).reshape(3,3)
    P1=k@np.column_stack((r1.T,-r1.T@c1)); P2=k@np.column_stack((r2.T,-r2.T@c2))
    h=cv2.triangulatePoints(P1,P2,np.asarray(p1,dtype=float).reshape(2,1),np.asarray(p2,dtype=float).reshape(2,1)).ravel()
    if abs(h[3]) < 1e-9: raise ValueError('point at infinity')
    point=h[:3]/h[3]
    err=max(np.linalg.norm(project(point,c1,r1,k)-p1),np.linalg.norm(project(point,c2,r2,k)-p2))
    if err > cfg['max_reprojection_error_px']: raise ValueError('reprojection error')
    return {'point_xyz_m':point.tolist(),'baseline_m':float(base),'parallax_deg':angle,'max_reprojection_error_px':float(err)}
