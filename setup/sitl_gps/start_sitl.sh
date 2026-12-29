#!/usr/bin/env bash
# Stage 2a: start ArduCopter SITL (GPS, Copter 4.5 image from docker/Dockerfile.ardupilot_sitl)
# for setup/sitl_gps/gps_sitl.launch. MAVLink on TCP 5760.
#   setup/sitl_gps/start_sitl.sh          start (removes an old ardupilot-sitl container)
#   setup/sitl_gps/start_sitl.sh stop
# Home heading 30 deg: the vehicle does not face north, so fcu_odom_as_vins' world is rotated
# against the FC's ENU frame and a missing conversion in the bridge shows up as wrong motion.
set -euo pipefail
name=ardupilot-sitl
docker rm -f "$name" >/dev/null 2>&1 || true
[[ "${1:-}" == stop ]] && exit 0
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
docker run -d --rm --network host --name "$name" -v "$here:/sitl_gps:ro" \
  --entrypoint /ardupilot/build/sitl/bin/arducopter ardupilot-sitl:copter-4.5 \
  --model quad --speedup 1 --home "${SITL_HOME:--35.363261,149.165230,584,30}" \
  --defaults /ardupilot/Tools/autotest/default_params/copter.parm,/sitl_gps/sitl_gps.parm -I0
echo "SITL started ($name). Logs: docker logs -f $name"
