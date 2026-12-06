#!/usr/bin/env bash
# Start only the visualization processes owned by this shell.
set -e
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."
source /opt/ros/jazzy/setup.bash
mode=${1:-live}
if [[ $mode != live && $mode != snapshot ]]; then echo 'usage: view.sh live | snapshot FILE' >&2; exit 2; fi
if [[ $mode == snapshot && ! -f ${2:-} ]]; then echo 'snapshot file required' >&2; exit 2; fi
domain=$(python3 -c 'from keybord_control.common import load_project_config; print(load_project_config()["ros_domain_id"])')
if [[ $mode == snapshot ]]; then domain=76; fi
export ROS_DOMAIN_ID="$domain" TARGET_MAPPING_ROS_DOMAIN_ID="$domain"
managed=false
lock="/tmp/ma52-live-view-${UID}-$domain.lock"
if [[ $mode == live && ${2:-} == --managed-backend ]]; then
  # The parent holds this same flock before it launches the simulator.
  [[ $# == 4 && $4 =~ ^[0-9]+$ && /proc/$$/fd/$4 -ef $lock ]] || { echo "Missing owner lock" >&2; exit 2; }
  flock -n "$4" || exit 2
  out=$3
  mkdir -- "$out"
  set -- live
  managed=true
else
  mkdir -p -- mission_planner/outputs
  out=$(mktemp -d "mission_planner/outputs/${mode}_$(date -u +%Y%m%dT%H%M%SZ)_XXXX")
fi
if [[ $mode == live && $managed == false ]]; then
  exec 9>"$lock"
  flock -n 9 || { echo 'A live planner view is already open.' >&2; exit 2; }
fi
pids=()
declare -A child_names=()
start() {
  local logname=$1
  shift
  # Python's background signal disposition is otherwise SIG_IGN in bash jobs.
  env --default-signal=INT "$@" > "$out/$logname.log" 2>&1 &
  pids+=("$!")
  child_names[$!]=$logname
}
cleanup() {
  trap - INT TERM EXIT
  for pid in "${pids[@]}"; do kill -INT "$pid" 2>/dev/null || true; done
  for _ in {1..30}; do
    if ! kill -0 "${pids[@]}" 2>/dev/null; then break; fi
    sleep .2
  done
  for pid in "${pids[@]}"; do kill -TERM "$pid" 2>/dev/null || true; done
  for pid in "${pids[@]}"; do wait "$pid" 2>/dev/null || true; done
}
trap cleanup EXIT
trap 'exit 0' INT TERM
echo "RViz $mode, domain $domain, outputs: $out"
if [[ $mode == live ]]; then
  if [[ ${GENERATED_WORLD_PATH:-} == '' ]]; then
    start scene python3 -m target_mapping.map_3d --evidence "$out"
    start vehicle python3 -m target_mapping.uav_3d
    mapping_config=target_mapping/config.json
  else
    # The MA52 scene map does not apply, but the drone, its camera axes and its path do.
    start vehicle python3 -m target_mapping.uav_3d --generated
    mapping_config=${GENERATED_TARGET_MAPPING_CONFIG:?generated mapping config is required}
  fi
  start mapping .venv-yolo/bin/python -m target_mapping.node --mode SIM_POSE_DEBUG --config "$mapping_config" --run-dir "$out/mapping"
  shift || true
  start planner python3 -m mission_planner.planner_node --out "$out" "$@"
  start executor python3 -m mission_planner.waypoint_executor
else
  start planner python3 -m mission_planner.planner_node --snapshot "$2"
fi
if [[ $managed == false ]]; then start rviz rviz2 -d target_mapping/rviz/target_mapping_3d.rviz; fi
exit_code=0
wait -n -p first_exit "${pids[@]}" || exit_code=$?
if [[ -n ${first_exit:-} ]]; then
  echo "View child ${child_names[$first_exit]} exited (code=$exit_code), see $out/${child_names[$first_exit]}.log" >&2
fi
exit "$exit_code"
