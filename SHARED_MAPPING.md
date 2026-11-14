# Shared mapping

Run from the repository root:

```sh
python3 mapping_example.py
python3 -m unittest test_shared_mapping -v
```

The example replays ten hand-written mock inputs and prints what was accepted, ignored or rejected. It does not connect to ROS or a UAV. `shared_mapping.py` uses the records in `mission_models.py` and Python's standard library. It does not do SLAM, map fusion, room segmentation or task selection.

## What goes in

| Input | Shaped like | Record |
| --- | --- | --- |
| Estimated pose | `nav_msgs/msg/Odometry`, e.g. `/drone2/kiss/odometry` | `PoseReading` |
| Transform to `map` | One TF already looked up at the pose time, e.g. `map -> drone2/odom` | `FrameTransform` |
| 3D map | `sensor_msgs/msg/PointCloud2` on `/map/cloud` | `CloudUpdate` |
| 2D map | `nav_msgs/msg/OccupancyGrid` on `/projected_map` | `GridUpdate` |
| Room activity | Survey, inspection or target-search report | `ActivityReport` |

The readers `pose_reading_from_odometry`, `cloud_from_message` and `grid_from_message` take plain dictionaries with the message fields. The points and cells stay with mapping; only a payload reference is kept.

## Rules

- **UAV names.** Pick a profile. `ros_slam` maps `drone1`–`drone3` and `root_sim` maps `drone_0`–`drone_2` to `uav-1`–`uav-3`. Any other name raises `MappingError`. Odometry must name the selected UAV’s `<namespace>/base_link` as its child frame.
- **Poses.** A pose keeps its producer, header time, frame and sequence number. It goes into `map` only with a transform for the same frames, on the same clock and within 0.1 s of the pose time. Otherwise the shared pose is `None` and the reason says why. Simulator truth is refused. An all-zero Odometry covariance is kept as unknown (`None`).
- **Cloud and grid.** They are separate layers and are never converted into each other. A cloud has no grid size. `grid_snapshot` makes a `MapSnapshot` only when mapping supplied a real map revision.
- **Order.** Each input kind has one owner producer. An update from another producer, a repeated sequence number, an older sequence number, an earlier time or a changed clock is ignored. One layer or coverage kind never overwrites another.
- **Coverage.** Survey goes to `Room.mapping_coverage`, inspection to `visual_coverage` and target search to `target_search_coverage`. A survey says nothing about inspection. Fraction stays `None` unless the report measured it.
- **Map changes.** `local_update` counts accepted updates in this view; it is not a map revision. A change in frame, upstream revision, or grid geometry marks coverage in the affected frames for review. The recorded fractions and viewpoints stay in place. The latest correction time for each frame determines whether older evidence still needs review.
- **Rooms.** The view has no rooms until a room source adds them. `rooms_from_layout` turns a `generate_world.py` layout into rooms with an `evaluation_only` origin, because generated rooms are fixture truth. They stay available for replay. Operational `WorldState` rejects evaluation-only room geometry and coverage.

## Limits

- All inputs are mocks. A ROS adapter still needs the real topics, frames and QoS checked on Ubuntu.
- The backend stamps `/map/cloud` when it publishes, not when the points were measured, and it does not publish a map revision. Detecting cloud corrections within the same frame requires an upstream revision. The example supplies mock revisions.
- The transform's own uncertainty is not added to the pose covariance.
- `CoverageEstimate` has no UAV field, so the UAV that did a survey or inspection is not stored.
- Corrected `/map/droneN/path` poses are history, not current poses, and are not read.
