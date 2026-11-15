#!/usr/bin/env bash
set -e
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."
source /opt/ros/jazzy/setup.bash
exec python3 main.py run --scene ma52 --drones 1 --detect "$@"
