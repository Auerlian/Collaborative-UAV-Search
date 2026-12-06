#!/usr/bin/env bash
# Run with bash after installing the system dependencies in README.md.
set -eo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.."
source /opt/ros/jazzy/setup.bash
for command in gz rviz2 ros2 patch; do command -v "$command" >/dev/null || { echo "Missing command: $command" >&2; exit 1; }; done
/usr/bin/python3 -c 'import cv2, numpy, scipy, yaml, PIL, matplotlib, rclpy, PyQt5, gz.transport13, gz.msgs10.image_pb2'
if [[ ! -x .venv-yolo/bin/python ]]; then /usr/bin/python3 -m venv --system-site-packages .venv-yolo; fi
if [[ "$(uname -m)" == aarch64 || "$(uname -m)" == arm64 ]]; then
    # The CUDA 11.8 wheel index used on x86_64 does not publish AArch64 wheels.
    .venv-yolo/bin/python -m pip install torch==2.7.1 torchvision==0.22.1
else
    .venv-yolo/bin/python -m pip install torch==2.7.1 torchvision==0.22.1 --index-url https://download.pytorch.org/whl/cu118
fi
.venv-yolo/bin/python -m pip install 'numpy<2' opencv-python==4.10.0.84 ultralytics==8.4.213 cffi==1.17.1 tzdata
.venv-yolo/bin/python -m pip check
.venv-yolo/bin/python -c 'import cv2, torch, ultralytics, rclpy; print("Inference environment:", ultralytics.__version__, torch.__version__, "CUDA ready:", torch.cuda.is_available())'
