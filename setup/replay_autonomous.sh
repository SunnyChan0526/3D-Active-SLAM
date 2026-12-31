#!/usr/bin/env bash
# Open-loop replay of a flight bag through the stage 2 autonomous planner (see
# setup/replay_autonomous.launch), with RViz. Private ROS master, so a running stack or the YOLO
# container is not touched. Run inside the container (docker/run.sh). After the recorded arming
# it calls hover and start_exploration as the pilot would after switching to GUIDED.
# The stack log goes to <out>.log.
# Usage: setup/replay_autonomous.sh <flight.bag> <out> [start s] [duration s] [rate]
#   GEOFENCE_MIN="[-5,-2,0.5]" GEOFENCE_MAX="[5,8,2.5]"  (planner frame: origin at arming,
#   +y = camera forward at arming), RVIZ=false to run without RViz.
set -eo pipefail
bag="$1" out="$2" start="${3:-0}" dur="${4:-}" rate="${5:-1}"
[[ -f "$bag" && -n "$out" ]] || { sed -n '2,10p' "$0"; exit 1; }
setup_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$setup_dir/source_active_slam.bash" >/dev/null 2>&1
export ROS_MASTER_URI=http://127.0.0.1:11398 ROS_IP=127.0.0.1
roscore -p 11398 >"$out.core.log" 2>&1 & core=$!
trap 'kill $follower 2>/dev/null; kill -INT $core 2>/dev/null || true' EXIT
sleep 4
rosparam set use_sim_time true
args=(start_rviz:=${RVIZ:-true})
[[ -n "${GEOFENCE_MIN:-}" ]] && args+=("geofence_min:=$GEOFENCE_MIN")
[[ -n "${GEOFENCE_MAX:-}" ]] && args+=("geofence_max:=$GEOFENCE_MAX")
python3 "$setup_dir/replay_cmd_odom.py" >"$out.cmd_odom.log" 2>&1 & follower=$!
roslaunch "$setup_dir/replay_autonomous.launch" "${args[@]}" >"$out.log" 2>&1 & stack=$!
sleep 25
# Pilot stand-in: once fcu_odom_as_vins has latched the arming origin, hover and start.
(
  rostopic echo -n 1 /fcu_odom_as_vins/origin >/dev/null 2>&1
  sleep 5
  echo "[replay] armed: hover: $(rosservice call /quadrotor/tracker_services/hover 2>&1 | tr '\n' ' ')"
  sleep 2
  echo "[replay] start_exploration: $(rosservice call /quadrotor/tracker_services/start_exploration 2>&1 | tr '\n' ' ')"
) & trig=$!
play=(rosbag play -q --clock -r "$rate" -s "$start")
[[ -n "$dur" ]] && play+=(-u "$dur")
"${play[@]}" "$bag" --topics /mavros/local_position/odom /mavros/state \
  /camera/color/image_raw/compressed /camera/color/camera_info \
  /camera/depth/image_rect_raw/compressedDepth /camera/depth/camera_info /tf_static \
  /car_cuboids /car_cuboids_body /semantic_range_bearing_measurements
kill $trig 2>/dev/null || true
echo "replay done; stack log $out.log. Ctrl-C closes RViz and the stack."
wait $stack 2>/dev/null || true
