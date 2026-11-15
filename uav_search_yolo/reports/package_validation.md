# Handoff package validation

Status: **PARTIAL — MA52 scene is a separately supplied dependency.** The code, UAV model and two weights were validated from an independently extracted ZIP. The exact MA52 scene was subsequently installed into that extraction from a separately held source directory using `scripts/install_scene.py`; it is deliberately absent from this public handoff because the scene/person/asset redistribution rights are not all established. A clean OS, fresh dependency installation and a second physical computer were not tested.

## Actual checks

1. Both packaged checkpoints loaded successfully with Ultralytics 8.4.213 and PyTorch 2.7.1+cu118 on the RTX 3070 Laptop GPU. The model names were `{0: game_figure}`. Using an authorized external 640×480 sample (not bundled), the original and optimized model each produced four valid detection boxes. `scripts/verify.sh` also checked both weight SHA-256 values and the fixed camera SDF.
2. From an ASCII-path ZIP extraction, `scripts/install_scene.py` verified and installed the separately provided MA52 package; Gazebo Harmonic actually loaded world `generated_world` and reported 215 source/world entities including 52 people and exactly one `drone_0`. The runtime scene and default optimized checkpoint paths were inside the extraction.
3. ROS 2 published 640×480 `rgb8` images, CameraInfo and static transforms `base_link → camera_sensor_frame → camera_optical_frame`. Measured CameraInfo K = `[467.742729187, 0, 320, 0, 467.742691040, 240, 0, 0, 1]`, D = five zeros. The only final velocity publisher was the existing supervisor.
4. Program-simulated native X11 input in the extracted project's camera GUI exercised T takeoff, W/A/S/D motion, R/F altitude, Q/E yaw, M mode switching, right-mouse yaw, Space capture and L landing. Mouse yaw changed 0.0936 rad. Landing reached STOPPED with motors disabled. This is not a claim of user-performed or real-world flight.
5. The optimized model performed real inference on the onboard camera feed; captured examples showed one detection at 0.8605 and a second frame with two at 0.9488/0.9197. Each saved PNG's decoded RGB bytes matched its exact ROS Image timestamp, and detector timestamps matched that frame. Over 67 READY samples after warmup, camera mean 9.66 FPS, detection 9.66 FPS and mean rolling inference latency 10.73ms.
6. The package's run manager received SIGINT after landing, closed its GUI, keyboard mode, bridge and Gazebo; the program exited with code 0. No project-owned processes were left running. The archive contains no training photos, venv, Gazebo cache, historical sessions or run logs.

The test used the same workstation's already installed system ROS 2 / Gazebo and an existing equivalent `.venv-yolo` environment linked only in the temporary test extraction. That link is not present in the handoff ZIP; reproducible fresh installation on another machine remains to be confirmed. Test image, flight images, ROS logs and screenshots are retained separately on the preparing workstation; they are not included in the archive.

## How to validate yourself

Follow the root `README.md`: obtain and install the separately licensed scene, install OS dependencies and run `scripts/setup.sh`, then run `scripts/verify.sh --image /path/to/authorized_test_image.png` and `scripts/run.sh`. The installer and launcher refuse missing or hash-modified scene data. The original model is `models/best.pt`; `models/best_optimized.pt` is the default. Both are checked in `manifest.json`.

See `model_comparison.md` for the bounded evaluation and known false-positive limitations. See `asset_licenses.md` and the root Windows upload guide before any public release. This report does not grant redistribution rights.
