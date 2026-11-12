# 3D Collaborative Drone LiDAR SLAM Stack — Usage Guide

Environment-independent 3D LiDAR SLAM stack supporting **single-drone** and **multi-drone (collaborative)** operation with a shared global point cloud and OctoMap.

---

## 1. Prerequisites & Build

```bash
# ROS 2 packages (Jazzy)
sudo apt install ros-jazzy-kiss-icp ros-jazzy-octomap-server \
                 ros-jazzy-octomap-msgs ros-jazzy-octomap-rviz-plugins

# Python libraries
pip install numpy scipy open3d gtsam
```

Build the SLAM packages:
```bash
colcon build --packages-select drone_measurements drone_frontend slam_backend
source install/setup.bash
```

---

## 2. Launching the SLAM Stack

Start your simulator, bag playback, or drone drivers separately, then launch either mode below.

### Option A: Single-Drone Mode
```bash
ros2 launch slam_backend slam_stack.launch.py
```

| Launch Argument | Default | Description |
|---|---|---|
| `drone_name` | `drone1` | Drone namespace prefix |
| `points_topic` | `/drone1/points` | Incoming 3D LiDAR PointCloud2 topic |
| `base_frame` | `drone1/base_link` | Drone body frame |
| `odom_frame` | `drone1/odom` | Drone local odometry frame |
| `map_frame` | `map` | Global shared map frame |
| `max_range` / `min_range` | `40.0` / `0.5` | LiDAR range limits (m) |
| `deskew` | `false` | Point cloud motion deskewing (`false` for Gazebo sim) |
| `octomap_resolution` | `0.20` | OctoMap voxel size (m) |
| `octomap_max_range` | `20.0` | Max raycast range for OctoMap insertion (m) |
| `use_sim_time` | `true` | Use `/clock` simulation time |
| `rviz` | `false` | Launch RViz2 |

### Option B: Multi-Drone Collaborative Mode (3 Drones, 1 Shared Map)
```bash
ros2 launch slam_backend multi_slam_stack.launch.py
```

Example with custom starting positions (`x,y,z,yaw` in meters and radians relative to `map`):
```bash
ros2 launch slam_backend multi_slam_stack.launch.py \
  drones:=drone1,drone2,drone3 \
  drone1_spawn:="0.0,0.0,0.0,0.0" \
  drone2_spawn:="20.0,0.0,0.0,0.0" \
  drone3_spawn:="10.0,17.3205,0.0,0.0" \
  octomap_resolution:=0.20 \
  use_sim_time:=true
```

| Launch Argument | Default | Description |
|---|---|---|
| `drones` | `drone1,drone2,drone3` | Comma-separated list of drone namespaces |
| `drone1_spawn` | `0.0,0.0,0.0,0.0` | Initial `x,y,z,yaw` (m, rad) of `drone1` in `map` |
| `drone2_spawn` | `20.0,0.0,0.0,0.0` | Initial `x,y,z,yaw` (m, rad) of `drone2` in `map` |
| `drone3_spawn` | `10.0,17.320508,0.0,0.0` | Initial `x,y,z,yaw` (m, rad) of `drone3` in `map` |
| `map_frame` | `map` | Global shared map frame |
| `max_range` / `min_range` | `40.0` / `0.5` | LiDAR range limits (m) |
| `deskew` | `false` | Point cloud motion deskewing |
| `octomap_resolution` | `0.20` | OctoMap voxel resolution (m) |
| `octomap_max_range` | `20.0` | Max raycast range for OctoMap insertion (m) |
| `use_sim_time` | `true` | Use `/clock` simulation time |
| `rviz` | `false` | Launch RViz2 |

---

## 3. Required Inputs (Per Drone `droneN`)

For each drone in `drones` (e.g., `drone1`, `drone2`, `drone3`), the environment/driver must provide:

| Input | Topic / Frame | Type | Notes |
|---|---|---|---|
| **3D LiDAR Cloud** | `/<droneN>/points` | `sensor_msgs/msg/PointCloud2` | 360° 3D point cloud (`x, y, z`) |
| **Sensor Extrinsic TF** | `<droneN>/base_link` $\rightarrow$ `<droneN>/lidar_link` | `tf2` static transform | Fixed offset from drone body to LiDAR |
| **Sim Clock** *(sim only)* | `/clock` | `rosgraph_msgs/msg/Clock` | Required when `use_sim_time:=true` |

*(Do **not** publish `world -> <droneN>/base_link` on TF while SLAM is running; KISS-ICP and the SLAM backend own the TF tree above `<droneN>/base_link`.)*

---

## 4. Outputs (For Navigation, Planning & Control)

### A. Global TF Tree & Per-Drone Poses
For every drone `droneN` (`drone1`, `drone2`, `drone3`):
```text
map ──(slam_backend)──> <droneN>/odom ──(kiss_icp, 10 Hz)──> <droneN>/base_link ──(static)──> <droneN>/lidar_link
```
* **Live global pose of `droneN`:** Query TF from `map` $\rightarrow$ `<droneN>/base_link`.
* **Local smooth odometry:** `/<droneN>/kiss/odometry` (`nav_msgs/msg/Odometry`).
* **Optimized trajectory per drone:** `/map/<droneN>/path` (`nav_msgs/msg/Path` in `map` frame).

### B. Shared Global Map Representations (in `map` frame)
All drones contribute to a single unified map in the `map` frame:

| Topic | Type | Description / Typical Consumer |
|---|---|---|
| `/map/cloud` | `sensor_msgs/msg/PointCloud2` | Merged, loop-corrected 3D point cloud from all drones ($0.2\text{ m}$ voxels) |
| `/octomap_binary` | `octomap_msgs/msg/Octomap` | Compact 3D occupancy octree (free vs. occupied) for 3D path planners |
| `/octomap_full` | `octomap_msgs/msg/Octomap` | Full probabilistic 3D octree |
| `/occupied_cells_vis_array` | `visualization_msgs/msg/MarkerArray` | Occupied 3D voxel centers $(x, y, z)$ in `map` — easy to read in Python & RViz |
| `/projected_map` | `nav_msgs/msg/OccupancyGrid` | 2D top-down occupancy grid slice |

---

## 5. Viewing & Saving the Shared Map

* **Live in RViz2:** Set **Fixed Frame** to `map`, then add:
  * `/map/cloud` (`PointCloud2`)
  * `/map/drone1/path`, `/map/drone2/path`, `/map/drone3/path` (`Path`)
  * `/occupied_cells_vis_array` (`MarkerArray`)
* **Save the OctoMap to disk after a run:**
  ```bash
  ros2 run octomap_server octomap_saver_node --ros-args -p octomap_path:=shared_map.bt
  ```
* **Inspect a saved `.bt` file offline:**
  ```bash
  sudo apt install octovis
  octovis shared_map.bt
  ```
