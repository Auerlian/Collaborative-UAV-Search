#!/usr/bin/env bash
# Launch the room search planner with a specified scene.
# Usage: start_search.sh [--scene ma52|generated] [additional args]
set -e
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
source /opt/ros/jazzy/setup.bash

# Default to MA52 for backward compatibility
scene="ma52"
if [[ "${1:-}" == "--scene" ]]; then
  scene="${2:-ma52}"
  shift 2
fi

# Generated worlds hold the chameleon target, so default to the checkpoint fine-tuned on it
# (train_target_detector.py at the repo root). An explicit --weights still wins.
weights=()
if [[ "$scene" == "generated" && " $* " != *" --weights "* ]]; then
  weights=(--weights model_weights/chameleon_best.pt)
fi

exec python3 main.py run --scene "$scene" --drones 1 --detect --search "${weights[@]}" "$@"
