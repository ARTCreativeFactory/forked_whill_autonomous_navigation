#!/usr/bin/env bash
set -euo pipefail

duration_sec="${1:-60}"
bag_output="${2:-/tmp/ouster_filter_acceptance}"

if ! [[ "${duration_sec}" =~ ^[1-9][0-9]*$ ]]; then
  echo "duration must be a positive integer" >&2
  exit 2
fi

if ! ros2 topic list | grep -Fxq /ouster/points; then
  echo "/ouster/points is not available; start the Ouster driver first" >&2
  exit 1
fi

python_pid=""
cpp_pid=""
cleanup() {
  if [[ -n "${python_pid}" ]]; then
    kill -INT "${python_pid}" 2>/dev/null || true
  fi
  if [[ -n "${cpp_pid}" ]]; then
    kill -INT "${cpp_pid}" 2>/dev/null || true
  fi
  wait "${python_pid}" "${cpp_pid}" 2>/dev/null || true
}
trap cleanup EXIT INT TERM

ros2 run lidar_obstacle_filter ouster_obstacle_filter.py \
  --ros-args --params-file \
  "$(ros2 pkg prefix lidar_obstacle_filter)/share/lidar_obstacle_filter/config/obstacle_filter_params.yaml" \
  -r __ns:=/python &
python_pid=$!

ros2 run lidar_obstacle_filter ouster_obstacle_filter_cpp \
  --ros-args --params-file \
  "$(ros2 pkg prefix lidar_obstacle_filter)/share/lidar_obstacle_filter/config/obstacle_filter_params.yaml" \
  -r __ns:=/shadow \
  -r /ouster/obstacles:=/shadow/ouster/obstacles \
  -r /ouster/clearing:=/shadow/ouster/clearing &
cpp_pid=$!

sleep 2
ros2 node info /python/ouster_obstacle_filter
ros2 node info /shadow/ouster_obstacle_filter
ros2 topic info --verbose /ouster/points
ros2 topic info --verbose /ouster/obstacles
ros2 topic info --verbose /shadow/ouster/obstacles

timeout --signal=INT "${duration_sec}" ros2 bag record \
  --output "${bag_output}" \
  /ouster/points \
  /ouster/obstacles /ouster/clearing \
  /shadow/ouster/obstacles /shadow/ouster/clearing || status=$?

status="${status:-0}"
if [[ "${status}" -ne 0 && "${status}" -ne 124 && "${status}" -ne 130 ]]; then
  exit "${status}"
fi

ros2 bag info "${bag_output}"
echo "Recorded Ouster acceptance data in ${bag_output}"
