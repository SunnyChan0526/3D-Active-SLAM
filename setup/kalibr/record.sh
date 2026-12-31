#!/usr/bin/env bash
# Record a Kalibr calibration bag from the D435i mounted on the drone (props off).
# Same camera settings as in flight (infra 640x480 30 Hz, IMU united by linear interpolation),
# IR emitter OFF (the dots break the Aprilgrid detection). See setup/kalibr/README.md.
#
#   docker/run.sh setup/kalibr/record.sh cameras   # slow motion in front of the board, 60 s
#   docker/run.sh setup/kalibr/record.sh imu       # all six axes excited, 90 s
#   options (env): KALIBR_OUT=<dir> (default setup/kalibr/runs), KALIBR_SECONDS=<s>
#
# Writes <out>/<mode>_<time>.bag and, for imu, <out>/imu.yaml with the measured IMU rate.
# Stop any other stack using the camera first (flight launch, handheld tests).
set -eo pipefail
mode="${1:-}"
case "$mode" in
  cameras) seconds="${KALIBR_SECONDS:-60}" ;;
  imu) seconds="${KALIBR_SECONDS:-90}" ;;
  *) echo "usage: $0 cameras|imu"; exit 1 ;;
esac
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
setup_dir="$(cd "$here/.." && pwd)"
source "$setup_dir/source_active_slam.bash" >/dev/null
out="${KALIBR_OUT:-$here/runs}"
mkdir -p "$out"; out="$(realpath "$out")"
stamp="$(date +%Y%m%d_%H%M%S)"
log="$out/${mode}_${stamp}"

export ROS_MASTER_URI=http://127.0.0.1:11330 ROS_IP=127.0.0.1 ROS_LOG_DIR="$out/ros_logs"
unset ROS_HOSTNAME
pids=()
cleanup() { for p in "${pids[@]}"; do kill -INT "$p" 2>/dev/null || true; done; wait 2>/dev/null || true; }
trap cleanup EXIT

if ! rs-enumerate-devices -s 2>/dev/null | grep -q -i "D435I"; then
  echo "No D435i found (rs-enumerate-devices). Plug the camera in; stop other camera users."
  exit 1
fi

roscore -p 11330 > "$log.master.log" 2>&1 & pids+=($!)
for i in {1..60}; do rosnode list >/dev/null 2>&1 && break; sleep .25; done

echo "Starting the camera (infra 640x480 30 Hz, IMU, no depth/color)..."
roslaunch realsense2_camera rs_camera.launch \
  enable_color:=false enable_depth:=false \
  enable_infra:=true enable_infra1:=true enable_infra2:=true \
  infra_width:=640 infra_height:=480 infra_fps:=30 \
  enable_gyro:=true enable_accel:=true unite_imu_method:=linear_interpolation \
  > "$log.camera.log" 2>&1 & pids+=($!)
for i in {1..60}; do
  rostopic list 2>/dev/null | grep -q /camera/imu && rosnode list 2>/dev/null | grep -q /camera/realsense2_camera && break
  sleep .5
done
sleep 3
rosrun dynamic_reconfigure dynparam set /camera/stereo_module emitter_enabled 0
echo "IR emitter off."

measure() {  # topic -> rate (Hz) over 5 s
  timeout 8 rostopic hz -w 1000 "$1" 2>/dev/null | awk '/average rate/ {r=$3} END {print r+0}'
}
r_ir1="$(measure /camera/infra1/image_rect_raw)"
r_ir2="$(measure /camera/infra2/image_rect_raw)"
r_imu="$(measure /camera/imu)"
echo "rates: infra1 ${r_ir1} Hz, infra2 ${r_ir2} Hz, imu ${r_imu} Hz"
if awk -v a="$r_ir1" -v b="$r_ir2" -v c="$r_imu" 'BEGIN {exit !(a < 25 || b < 25 || c < 150)}'; then
  echo "Rates too low (want infra ~30, imu >= 200). Check the USB 3 cable / port; see $log.camera.log"
  exit 1
fi

if [ "$mode" = imu ]; then
  # Kalibr IMU model. Noise values: typical D435i (BMI055) numbers used with Kalibr, already
  # inflated; replace with an Allan-variance result if one is made (README, step 6).
  cat > "$out/imu.yaml" <<EOF
rostopic: /camera/imu
update_rate: $(printf '%.0f' "$r_imu")
accelerometer_noise_density: 1.86e-03
accelerometer_random_walk: 4.33e-04
gyroscope_noise_density: 1.87e-04
gyroscope_random_walk: 2.66e-05
EOF
  echo "wrote $out/imu.yaml (update_rate $(printf '%.0f' "$r_imu"))"
fi

echo
if [ "$mode" = cameras ]; then
  echo "CAMERAS: hold the board fully in view of BOTH images; move slowly (no blur), tilt it"
  echo "up to ~45 deg, cover the image corners, 0.5-1.5 m away."
else
  echo "IMU: keep the board in view; smooth but lively motion: roll, pitch, yaw back and forth,"
  echo "then up/down, left/right, forward/back. Each axis several times. No knocks."
fi
read -r -p "Press Enter to record ${seconds} s (Ctrl-C to cancel)... " _
for i in 3 2 1; do echo "$i"; sleep 1; done
echo "RECORDING ${seconds} s"
rosbag record --lz4 --duration="$seconds" -O "$log.bag" \
  /camera/infra1/image_rect_raw /camera/infra2/image_rect_raw \
  /camera/infra1/camera_info /camera/infra2/camera_info /camera/imu \
  > "$log.record.log" 2>&1
echo "done: $log.bag"
rosbag info "$log.bag" | grep -E "duration|infra1/image_rect_raw|infra2/image_rect_raw|/camera/imu"
