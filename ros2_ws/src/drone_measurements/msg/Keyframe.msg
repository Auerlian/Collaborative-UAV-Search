string robot_id
uint64 keyframe_id
std_msgs/Header header
geometry_msgs/Pose pose
sensor_msgs/PointCloud2 downsampled_cloud
float32[] scan_key

# 2D Scan Context matrix (flattened row-major)
float32[] scan_context
uint32 scan_context_rows
uint32 scan_context_cols