# Mission Planner deployment and defence validation

27 November 2026, University of Birmingham Intelligent Robotics. Both runs below completed an actual MA52 room task through the current, unmodified flight and planner code. Native keyboard events were sent to the real camera window. Camera frames, RViz markers, candidate selections and coverages were observed from the running simulation. Gazebo physics and the final camera model were preserved.

| Measure | Recorded defence flight | Independent package extraction |
| --- | --- | --- |
| Run | run_20261127T210932_783803Z_f8b19f3a | run_20261127T211232_287584Z_581cb64a |
| Room and coverage | Room 0, 143/267 → 267/267 | Room 0, 143/267 → 267/267 |
| AUTO_ROOM elapsed | 101.60 s | 101.05 s |
| Settled / attempted viewpoints | 3 / 4 | 3 / 4 |
| YOLO detection records / confirmed 3D tracks | 101 / 0 | 98 / 0 |
| Terminal state | SEARCH_COMPLETE, zero acknowledged, manual ready, landed | SEARCH_COMPLETE, zero acknowledged, manual ready, landed |

In each run, the subsequent control probe monitored both public and actuator Twist topics for at least 10 s. All observed components remained zero. A repeated H was rejected. Manual W and controlled L landing were exercised. A single supervisor owned the final command. Each launch loaded 215 Gazebo models with 52 figures, 17 regions and one UAV. The RViz display used the current map and camera sources. The planner's total covers all three height bands while the visual foreground shows only the middle band.

## Clean deployment

The launch was performed from a fresh full-demo archive extraction into a temporary path containing spaces, with a separate ROS domain 86 and Gazebo partition. Only those two values were changed in the test copy. The launcher, all runtime Python/sh files, scene content and checkpoint were rechecked against the published payload. The system ROS, Gazebo, GPU driver and installed Python wheels were reused via a fresh virtual environment. Its temporary Gazebo home and Fuel cache were empty independently of the assignment cache. The camera program loaded the actual `best_optimized.pt` checkpoint. The input checkpoint SHA-256 was `bab589d77e071c0ae12cc046b619849f9b6cd02db8c9e6d92566dba3ab5fa30d`.

A separate image invocation from the bundled CV module returned a positive detection and an empty negative result. The offline planner CLI completed independently of the GUI. Full current regression was **155 passed** on the source workspace and **155 passed** from the relocated extraction with 49 optional historical fixture inputs installed by SHA-256. Both suites emitted three existing protobuf deprecation warnings. These fixture inputs are separate from the runtime archive. The default full-demo launch uses only its bundled MA52 source assets and working model. The package contains no virtual environments, training collection or original video.

[Recording run result](../examples/recorded/room_result.json) · [Relocated run result](../examples/relocated/room_result.json) · [Relocated ROS acceptance](../examples/relocated/supervisor_acceptance.json) · [RViz terminal screenshot](../examples/relocated/rviz_room_terminal.png) · [Camera screenshot](../examples/relocated/camera_room_terminal.png) · [Workspace tests](../examples/workspace_unit_tests.txt) · [Extracted tests](../examples/relocated_unit_tests.txt) · [Standalone CV result](../examples/standalone_cv.json)

## Recording recovery and limits

The first setup attempt halted on the ground after a one-off Torch approximate-clock assertion. Two private-display attempts then failed during setup before takeoff. The recorder switched to an authenticated Xvfb desktop with the Gazebo renderer kept on the normal hardware-backed desktop. This changed the capture environment only. The final footage uses one synchronized desktop stream and a separate whole-scene RViz shot from the relocated validation run. The metrics in the film are those of the recording flight. The separately opened, visualization-only overview RViz required targeted cleanup after the UAV had landed. Both production launchers exited normally. See [overview cleanup](../examples/relocated/overview_cleanup.json). Labels show the played speed in fast segments. The terminal transition is at normal speed.

This exercise covers simulation geometry and ground-truth pose. Hardware flight, cross-room and multi-aircraft coordination, SLAM integration, reliable 3D target identities, second-host installation and sustained navigation under dynamic obstacles remain untested. Geometric coverage does not guarantee that every visible or hidden target was detected.
