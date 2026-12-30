#!/usr/bin/env bash
# Replay a flight bag recorded with images (from 2026-12-23) through mapping, SLAM and the
# planner, on a private ROS master so a running stack or the YOLO container is not touched.
# Run inside the container (docker/run.sh). The replay's own outputs are recorded to <out.bag>
# and the stack log goes to <out.bag>.log.
# Usage: setup/replay_flight.sh [--redetect] <flight.bag> <out.bag> [start s] [duration s] [rate]
#   default      plays the detections recorded in flight
#   --redetect   detects again on the recorded images (needs docker/yolo_gpu.sh start), to test
#                detection changes such as min_near_ratio
# At the end it lists the landmarks of the flight and of the replay. Extra roslaunch arguments:
#   REPLAY_ARGS="min_near_ratio:=0.3" setup/replay_flight.sh --redetect ...
set -eo pipefail
redetect=false
if [[ "${1:-}" == --redetect ]]; then redetect=true; shift; fi
bag="$1" out="$2" start="${3:-0}" dur="${4:-}" rate="${5:-1}"
[[ -f "$bag" && -n "$out" ]] || { sed -n '2,12p' "$0"; exit 1; }
[[ "$out" == *.bag ]] || out="$out.bag"   # rosbag record adds it
setup_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$setup_dir/source_active_slam.bash" >/dev/null 2>&1
export ROS_MASTER_URI=http://127.0.0.1:11398 ROS_IP=127.0.0.1
detections=(/car_cuboids /car_cuboids_body /semantic_range_bearing_measurements)
if $redetect; then
  # Without the GPU server detect.py falls back to the CPU (3.5 s per image) and misses chairs.
  yolo="${ACTIVESLAM_YOLO_SERVER:-127.0.0.1:8765}"
  if ! python3 -c 'import socket, sys; socket.create_connection((sys.argv[1], int(sys.argv[2])), 3)' \
      "${yolo%:*}" "${yolo##*:}" 2>/dev/null; then
    echo "No YOLO server at $yolo. On the Jetson host: docker/yolo_gpu.sh start"; exit 1
  fi
  export ACTIVESLAM_YOLO_SERVER="$yolo"
  detections=()
fi
roscore -p 11398 >"$out.core.log" 2>&1 & core=$!
trap 'kill -INT $core 2>/dev/null || true' EXIT
sleep 4
rosparam set use_sim_time true
roslaunch "$setup_dir/replay_flight.launch" redetect:=$redetect ${REPLAY_ARGS:-} >"$out.log" 2>&1 & stack=$!
sleep 25
rosbag record -q -O "$out" /vins_estimator/odometry /factor_graph_atl/quadrotor/high_freq_odom \
  /planning_vis/handheld_goal /exploration_node/handheld_status /mavros/state \
  /factor_graph_atl/optimized_point_landmarks /factor_graph_atl/loop_closure_submap \
  /semantic_range_bearing_measurements /car_cuboids >/dev/null 2>&1 & rec=$!
sleep 2
play=(rosbag play -q --clock -r "$rate" -s "$start")
[[ -n "$dur" ]] && play+=(-u "$dur")
"${play[@]}" "$bag" --topics /mavros/local_position/odom /mavros/state \
  /camera/color/image_raw/compressed /camera/color/camera_info \
  /camera/depth/image_rect_raw/compressedDepth /camera/depth/camera_info /tf_static \
  ${detections[@]+"${detections[@]}"}
sleep 3
kill -INT $rec; sleep 3
kill -INT $stack; wait $stack 2>/dev/null || true
echo "replay done: $out"
if $redetect; then
  echo "Detections (log $out.log): $(grep -c 'NEAR-RATIO.*kept' "$out.log" || true) kept," \
       "$(grep -c 'NEAR-RATIO.*REJECTED' "$out.log" || true) rejected by the near-pixel check"
  grep -q 'Semantic YOLO: using GPU server' "$out.log" ||
    echo "WARNING: detection did not use the GPU server; the landmark count is not reliable."
fi
python3 "$setup_dir/landmark_report.py" "$bag" "$out"
