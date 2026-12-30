#!/usr/bin/env bash
# Watch the drone's Active SLAM from a laptop (Ubuntu 20.04 + ROS Noetic) over Wi-Fi.
# Ubuntu 22.04 or newer (no Noetic packages): use laptop_docker.sh with the same arguments.
#
# On the Jetson start the stack with setup/start_fcu_flight.sh (sets ROS_IP, no RViz);
# it prints the Jetson IP. Then on the laptop:
#   ./laptop_rviz.sh <jetson-ip>            RViz with the lighter laptop config
#   ./laptop_rviz.sh <jetson-ip> --guide    direction guide in this terminal
#   ./laptop_rviz.sh <jetson-ip> --check    connection and topic rates only
# Options: --port N (ROS master port on the Jetson, default 11311).
#
# Copy this folder to the laptop once (scp follows the guide symlink):
#   scp -r jetson@<jetson-ip>:<repo>/setup/laptop ~/activeslam_laptop
set -eo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

jetson_ip="" port=11311 mode=rviz
while [[ $# -gt 0 ]]; do
  case "$1" in
    --port) port="$2"; shift 2 ;;
    --guide) mode=guide; shift ;;
    --check) mode=check; shift ;;
    -h|--help) sed -n '2,14p' "$0"; exit 0 ;;
    *) jetson_ip="$1"; shift ;;
  esac
done
[[ -n "$jetson_ip" ]] || { echo "usage: $0 <jetson-ip> [--port N] [--guide|--check]"; exit 1; }

[[ -f /opt/ros/noetic/setup.bash ]] || { echo "ROS Noetic not found: sudo apt install ros-noetic-desktop"; exit 1; }
source /opt/ros/noetic/setup.bash
# RViz draws landmarks with package://sloam/resource/chair.stl. Only /opt/ros is sourced here,
# so point ROS at the sloam package in this repo (after the source, which resets the path).
sloam_dir="${ACTIVESLAM_SLOAM_DIR:-$here/../../src/kr_3d_active_ms_slam/generic_sloam/sloam}"
if [[ -f "$sloam_dir/package.xml" ]]; then
  export ROS_PACKAGE_PATH="$(cd "$sloam_dir" && pwd):$ROS_PACKAGE_PATH"
else
  echo "sloam package not found at $sloam_dir: chair models will not show (run from the repo clone)."
fi

# This laptop's address on the route to the Jetson: the Jetson sends data back to it.
laptop_ip="$(python3 -c 'import socket,sys; s=socket.socket(socket.AF_INET, socket.SOCK_DGRAM); s.connect((sys.argv[1], 9)); print(s.getsockname()[0])' "$jetson_ip" 2>/dev/null || true)"
[[ -n "$laptop_ip" ]] || { echo "No route to $jetson_ip. Same Wi-Fi / hotspot?"; exit 1; }
export ROS_MASTER_URI="http://$jetson_ip:$port" ROS_IP="$laptop_ip"
unset ROS_HOSTNAME
echo "ROS_MASTER_URI=$ROS_MASTER_URI  ROS_IP=$ROS_IP"

if ! timeout 6 rostopic list >/dev/null 2>&1; then
  echo "Cannot reach the ROS master at $ROS_MASTER_URI."
  echo "  - Is the stack running on the Jetson? (setup/start_fcu_flight.sh)"
  echo "  - Right IP and port? ping $jetson_ip ; the stack may use --port 11399."
  echo "  - Laptop firewall: sudo ufw status (allow traffic from $jetson_ip)."
  exit 1
fi

# Master reachable is not enough: data comes straight from each node, so the Jetson must
# advertise an address this laptop can reach (ROS_IP), and the laptop must accept connections.
rate() {   # average rate in Hz over ~7 s, 0 if nothing arrived
  local r
  r="$( (timeout 7 rostopic hz -w 10 "$1" 2>/dev/null || true) | grep -m1 -oP 'average rate: \K[0-9.]+' || true)"
  echo "${r:-0}"
}
state_rate="$(rate /mavros/state)"
if [[ "$state_rate" == 0 ]]; then
  echo "Topics are listed but no data arrives (/mavros/state)."
  echo "  - Start the Jetson with setup/start_fcu_flight.sh, or export ROS_IP=<jetson-wifi-ip> there."
  echo "    Without it the Jetson advertises its hostname, which this laptop cannot resolve:"
  rosnode info /mavros 2>/dev/null | grep -m1 -oP 'contacting node \K\S+' | sed 's/^/      /' || true
  echo "  - Laptop firewall must allow connections from $jetson_ip (sudo ufw status)."
  exit 1
fi
echo "Connected: /mavros/state at $state_rate Hz"

missing=()
for p in compressed_image_transport compressed_depth_image_transport; do
  rospack find "$p" >/dev/null 2>&1 || missing+=("$p")
done
if [[ ${#missing[@]} -gt 0 ]]; then
  echo "Missing ${missing[*]}: the RViz image panels stay black."
  echo "  sudo apt install ros-noetic-image-transport-plugins"
fi

case "$mode" in
  check)
    for t in /camera/color/image_raw/compressed /camera/depth/image_rect_raw/compressedDepth \
             /factor_graph_atl/quadrotor/high_freq_odom /sdf_map/occupancy_global /planning_vis/handheld_goal; do
      printf '  %-48s %s Hz\n' "$t" "$(rate "$t")"
    done
    echo "(rates below the Jetson's mean Wi-Fi limits; planner goals appear only after arming)"
    ;;
  guide)
    exec python3 "${ACTIVESLAM_GUIDE:-$here/handheld_direction_guide.py}"
    ;;
  rviz)
    # The guard reconnects topics RViz missed and restarts it when the Jetson stack restarts.
    exec python3 "$here/rviz_guard.py" rviz -d "$here/real_robot_laptop.rviz"
    ;;
esac
