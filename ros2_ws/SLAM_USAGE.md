# 3D Drone LiDAR SLAM Stack — Team Usage Guide

## 1. Prerequisites

```bash
# ROS 2 packages (Jazzy)
sudo apt install ros-jazzy-kiss-icp ros-jazzy-octomap-server \
                 ros-jazzy-octomap-msgs ros-jazzy-octomap-rviz-plugins

# Python libraries
pip install numpy scipy open3d gtsam
```

Build the workspace:
```bash
colcon build --packages-select drone_measurements drone_frontend slam_backend
source install/setup.bash
```

---

## 2. Launch

The SLAM launch file is environment-independent (start your simulator or drone driver separately):

```bash
ros2 launch slam_backend slam_stack.launch.py
```

Optional arguments (with defaults):
```bash
ros2 launch slam_backend slam_stack.launch.py \
  drone_name:=drone1 \
  points_topic:=/drone1/points \
  base_frame:=drone1/base_link \
  odom_frame:=drone1/odom \
  map_frame:=map \
  use_sim_time:=true \
  rviz:=false
```

---

## 3. Required Inputs

The SLAM stack only requires **3D LiDAR scans** and the static sensor mount TF:

| Input | Topic / Frame | Type | Notes |
|---|---|---|---|
| **3D LiDAR Cloud** | `/drone1/points` | `sensor_msgs/msg/PointCloud2` | 360° 3D point cloud (`x, y, z`) |
| **Sensor Extrinsic TF** | `drone1/base_link` $\rightarrow$ `drone1/lidar_link` | `tf2` static transform | Offset from drone body to LiDAR |
| **Sim Clock** *(sim only)* | `/clock` | `rosgraph_msgs/msg/Clock` | Needed when `use_sim_time:=true` |

*(Note: Do **not** broadcast `world -> drone1/base_link` from ground truth while SLAM is running.)*

---

## 4. Outputs (For Navigation, Planning & Control)

### A. Pose & TF Tree
```text
map ──(slam_backend)──> drone1/odom ──(kiss_icp, 10 Hz)──> drone1/base_link ──(static)──> drone1/lidar_link
```
* **Live global drone pose:** Query TF from `map` $\rightarrow$ `drone1/base_link`.
* **Local smooth odometry:** `/kiss/odometry` (`nav_msgs/msg/Odometry`).
* **Optimized trajectory:** `/map/drone1/path` (`nav_msgs/msg/Path` in `map` frame).

### B. Map Representations (in `map` frame)
| Topic | Type | Description / Typical Consumer |
|---|---|---|
| `/map/cloud` | `sensor_msgs/msg/PointCloud2` | Merged, loop-corrected 3D point cloud map ($0.2\text{ m}$ voxels) |
| `/octomap_binary` | `octomap_msgs/msg/Octomap` | Compact 3D occupancy octree (free vs. occupied) for 3D planners |
| `/octomap_full` | `octomap_msgs/msg/Octomap` | Full probabilistic 3D octree |
| `/occupied_cells_vis_array` | `visualization_msgs/msg/MarkerArray` | Occupied 3D voxel centers $(x, y, z)$ — easy to read in Python & RViz |
| `/projected_map` | `nav_msgs/msg/OccupancyGrid` | 2D top-down occupancy grid slice |

---

## 5. Viewing & Saving the OctoMap

* **Live in RViz2:** Set **Fixed Frame** to `map`, then add `/map/cloud` (`PointCloud2`), `/map/drone1/path` (`Path`), and `/occupied_cells_vis_array` (`MarkerArray`).
* **Save OctoMap to disk after a run:**
  ```bash
  ros2 run octomap_server octomap_saver_node --ros-args -p octomap_path:=map.bt
  ```
* **View saved `.bt` file offline:**
  ```bash
  sudo apt install octovis
  octovis map.bt
  ```
