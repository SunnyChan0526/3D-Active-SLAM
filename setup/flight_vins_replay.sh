#!/usr/bin/env bash
# Stage 3a: replay a flight bag into VINS alone (private master, sim time) and compare with GPS.
# Needs a bag recorded with record_vins:=true (fcu_odom_mapping.launch, from 2026-12-31): camera
# IMU and PNG infrared images. The PNG images are decoded back to the topics VINS reads.
# Usage (in the container): flight_vins_replay.sh <flight.bag> <out_dir> [start s] [duration s] [rate]
#   config: VINS_CONFIG=<yaml> (default: the handheld calibration, realsense_d435i_sunny)
# Writes <out_dir>/vins.bag (VINS odometry and the recorded FCU odometry), vins.log, and the
# comparison of compare_vins_gps.py in <out_dir>/compare.txt.
set -eo pipefail
setup_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$setup_dir/source_active_slam.bash" >/dev/null
bag="$(realpath "$1")"; out="$2"; start="${3:-0}"; duration="${4:-}"; rate="${5:-1}"
config="${VINS_CONFIG:-$(rospack find vins)/../config/realsense_d435i_sunny/realsense_stereo_imu_config.yaml}"
rm -rf "$out"; mkdir -p "$out"; out="$(realpath "$out")"
export ROS_MASTER_URI=http://127.0.0.1:11322 ROS_IP=127.0.0.1 ROS_LOG_DIR="$out/ros_logs"
unset ROS_HOSTNAME
pids=()
cleanup() { for p in "${pids[@]}"; do kill -INT "$p" 2>/dev/null || true; done; wait 2>/dev/null || true; }
trap cleanup EXIT
roscore -p 11322 > "$out/master.log" 2>&1 & pids+=($!)
for i in {1..60}; do rosnode list >/dev/null 2>&1 && break; sleep .25; done
rosparam set /use_sim_time true
rosbag info "$bag" | grep -q /camera/infra1/png/compressed || {
  echo "$bag has no /camera/infra1/png/compressed: recorded before record_vins (2026-12-31)?"; exit 1; }
for s in 1 2; do
  rosrun image_transport republish compressed in:=/camera/infra$s/png raw out:=/camera/infra$s/image_rect_raw \
    __name:=infra${s}_decode > "$out/decode$s.log" 2>&1 & pids+=($!)
done
rosrun vins vins_node "$config" > "$out/vins.log" 2>&1 & pids+=($!)
sleep 4
rosbag record -O "$out/vins.bag" /vins_estimator/odometry /mavros/local_position/odom /mavros/state \
  > "$out/record.log" 2>&1 & rec=$!; pids+=($rec)
sleep 2
play=(--clock -q --delay=2 -r "$rate" -s "$start")
[ -n "$duration" ] && play+=(-u "$duration")
echo "replay start $(date +%T)"
rosbag play "${play[@]}" "$bag" --topics /camera/imu /camera/infra1/png/compressed \
  /camera/infra2/png/compressed /camera/infra1/camera_info /camera/infra2/camera_info /tf_static \
  /mavros/local_position/odom /mavros/state > "$out/play.log" 2>&1
sleep 3
kill -INT $rec; wait $rec 2>/dev/null || true
echo "VINS failure detections: $(grep -c 'failure detection' "$out/vins.log" || true)" | tee "$out/compare.txt"
python3 "$setup_dir/compare_vins_gps.py" "$out/vins.bag" | tee -a "$out/compare.txt"
