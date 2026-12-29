#!/usr/bin/env bash
# Stage 2a SITL suite. Each run gets a fresh SITL and a fresh gps_sitl.launch (trackers_manager's
# safety and the planner's map do not reset), then one test. Run on the host (not in Docker).
#   setup/sitl_gps/run_suite.sh                 safety scenarios, then 3 explorations, then planner kill
#   setup/sitl_gps/run_suite.sh frame explore1  only these runs
# Runs: frame speed vision (safety_test.py), explore1 explore2 explore3 (explore_test.py),
#       plannerkill (explore_test.py --kill-planner-after 60).
# Output: setup/sitl_gps/runs/<stamp>/<run>.log (test), <run>_stack.log (roslaunch), bags in runs/.
# Follow the running stack with: tail -F setup/sitl_gps/runs/current_stack.log
set -uo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
repo="$(cd "$here/../.." && pwd)"
runs=("$@")
(( ${#runs[@]} )) || runs=(frame speed vision explore1 explore2 explore3 plannerkill)
out="$here/runs/$(date +%Y%m%d_%H%M%S)"
mkdir -p "$out"
summary="$out/summary.txt"

stop_stack() {
  docker stop -t 15 activeslam >/dev/null 2>&1 || true
  for _ in $(seq 1 30); do docker ps -q -f name=^activeslam$ | grep -q . || break; sleep 1; done
}

for run in "${runs[@]}"; do
  case "$run" in
    frame|speed|vision) test=(python3 -u setup/sitl_gps/safety_test.py --scenario "$run") ;;
    explore*) test=(python3 -u setup/sitl_gps/explore_test.py) ;;
    plannerkill) test=(python3 -u setup/sitl_gps/explore_test.py --kill-planner-after 60) ;;
    *) echo "unknown run $run"; exit 1 ;;
  esac
  echo "===== $run  $(date +%T) ====="
  stop_stack
  "$here/start_sitl.sh" >/dev/null
  ln -sf "$out/${run}_stack.log" "$here/runs/current_stack.log"
  (cd "$repo" && docker/run.sh roslaunch setup/sitl_gps/gps_sitl.launch bag_prefix:="sitl_${run}" \
      > "$out/${run}_stack.log" 2>&1 &)
  for _ in $(seq 1 90); do
    sleep 2
    docker exec activeslam bash -lc 'source /opt/ros/noetic/setup.bash; rosservice list 2>/dev/null' 2>/dev/null \
      | grep -q /quadrotor/tracker_services/start_exploration && break
  done
  sleep 5
  (cd "$repo" && docker/run.sh "${test[@]}") 2>&1 | tee "$out/$run.log"
  rc=${PIPESTATUS[0]}
  echo "$run: $( [[ $rc == 0 ]] && echo PASS || echo "FAIL (rc $rc)" )  $(grep -m1 'checks passed' "$out/$run.log")" | tee -a "$summary"
  stop_stack
done
"$here/start_sitl.sh" stop
echo; echo "===== summary ($out) ====="; cat "$summary"
