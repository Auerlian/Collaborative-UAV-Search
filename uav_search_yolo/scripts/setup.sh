#!/usr/bin/env bash
set -eo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."
if [[ ! -f /opt/ros/jazzy/setup.bash ]]; then echo 'Install ROS 2 Jazzy first.' >&2; exit 1; fi
source /opt/ros/jazzy/setup.bash
command -v gz >/dev/null || { echo 'Install Gazebo Harmonic and ros_gz_bridge first.' >&2; exit 1; }
python3 -c 'import rclpy, numpy, yaml, PIL, PyQt5' || { echo 'Install system ROS Python, NumPy, PyYAML, Pillow and PyQt5.' >&2; exit 1; }
if [[ ! -e .venv-yolo/bin/python ]]; then python3 -m venv --system-site-packages .venv-yolo; fi
.venv-yolo/bin/python -m pip install 'torch==2.7.1' 'torchvision==0.22.1' --index-url https://download.pytorch.org/whl/cu118
.venv-yolo/bin/python -m pip install 'numpy<2' 'opencv-python==4.10.0.84' 'ultralytics==8.4.213'
echo 'Environment ready. Install the separately provided scene with scripts/install_scene.py.'
