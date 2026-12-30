#!/usr/bin/env bash
# Start the no-VINS flight stack (fcu_odom_mapping.launch) so a laptop can watch it.
# Run inside the container (docker/run.sh):
#   setup/start_fcu_flight.sh [roslaunch args...]   e.g. start_rviz:=true record:=false
#   setup/start_fcu_flight.sh --guide               direction guide (second terminal)
#   setup/start_fcu_flight.sh --handheld            walking test: pose, map and planner
#                                                   without arming (handheld_test:=true)
# Options: --ip A.B.C.D (Jetson address the laptop reaches; default: the Wi-Fi/default
#          route address), --port N (ROS master port, default 11311).
#
# Sets ROS_IP to the Jetson's network address: without it nodes advertise the hostname,
# which the laptop cannot resolve, so it lists topics but receives no data. RViz is off by
# default (start_rviz:=true to keep it here); watch on the laptop with
# setup/laptop/laptop_rviz.sh <jetson-ip>.
set -eo pipefail
setup_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

ip="" port=11311 guide=false args=()
while [[ $# -gt 0 ]]; do
  case "$1" in
    --ip) ip="$2"; shift 2 ;;
    --port) port="$2"; shift 2 ;;
    --guide) guide=true; shift ;;
    --handheld) args+=(handheld_test:=true); shift ;;
    -h|--help) sed -n '2,15p' "$0"; exit 0 ;;
    *) args+=("$1"); shift ;;
  esac
done

# The container has no `ip` command: source address of the default route via a UDP socket
# (sends nothing), else the first non-docker address from hostname -I.
if [[ -z "$ip" ]]; then
  ip="$(python3 -c 'import socket; s=socket.socket(socket.AF_INET, socket.SOCK_DGRAM); s.connect(("1.1.1.1", 9)); print(s.getsockname()[0])' 2>/dev/null || true)"
fi
if [[ -z "$ip" ]]; then   # no default route (e.g. isolated hotspot)
  ip="$(hostname -I 2>/dev/null | tr ' ' '\n' | grep -vE '^(172\.17\.|127\.)' | grep -m1 -E '^[0-9.]+$' || true)"
fi
[[ -n "$ip" ]] || { echo "No network address found; pass --ip"; exit 1; }

source "$setup_dir/source_active_slam.bash" >/dev/null 2>&1
export ROS_IP="$ip" ROS_MASTER_URI="http://$ip:$port"
unset ROS_HOSTNAME

if $guide; then
  exec python3 "$setup_dir/handheld_direction_guide.py"
fi

[[ " ${args[*]} " == *" start_rviz:="* ]] || args+=(start_rviz:=false)
cat <<EOF
================================================================
 Jetson ROS master: $ROS_MASTER_URI   (ROS_IP=$ROS_IP)
 On the laptop:     ./laptop_rviz.sh $ip$( [[ "$port" != 11311 ]] && echo " --port $port")
 Direction guide:   $0 --guide$( [[ "$port" != 11311 ]] && echo " --port $port")   (2nd terminal, or laptop --guide)
================================================================
EOF
exec roslaunch "$setup_dir/fcu_odom_mapping.launch" "${args[@]}"
