# kr_ardupilot_bridge

Connects the KR planner and trackers to an ArduPilot flight controller through MAVROS.

```
VINS /vins_estimator/odometry ──► ardupilot_bridge ──► /mavros/vision_pose/pose   (EKF3 external nav)
trackers_manager position_cmd ──► ardupilot_bridge ──► /mavros/setpoint_raw/local (GUIDED: pos + vel [+ acc] + yaw)
```

ArduPilot's own position controller flies the drone. The SO3 controller and
`kr_mavros_interface` (attitude + thrust) are not used, so no thrust mapping
has to be tuned.

## Safety behaviour
- The bridge **never arms, takes off or changes mode**. The pilot arms and switches to GUIDED on the RC, and can switch back to LOITER, ALT_HOLD or STABILIZE at any time.
- Setpoints are sent only when **all** of these hold. Otherwise nothing is sent and ArduPilot holds its last target:
  - `position_cmd` is newer than `cmd_timeout` (0.2 s)
  - vision is newer than `vision_timeout` (0.3 s, measured by arrival time, so VINS latency counts)
  - the target is inside `geofence_min`..`geofence_max`
  - the target is within `max_jump` (1.0 m) of the vehicle
  - every value is finite
- Velocity and acceleration feed-forward are scaled down to `max_speed` (0.5 m/s) and `max_accel`.
- Acceleration feed-forward is off by default (`use_accel:=false`).
- The reason for the current state is published on `~status` and logged whenever it changes.

## Run
```bash
roslaunch kr_ardupilot_bridge ardupilot_bridge.launch fcu_url:=/dev/ttyACM0:921600
# SITL:
roslaunch kr_ardupilot_bridge ardupilot_bridge.launch fcu_url:=udp://127.0.0.1:14550@
```
Image: `docker/Dockerfile.mavros` builds `activeslam:noetic-mavros`, which adds MAVROS and the GeographicLib datasets. `docker/run.sh` picks that image automatically on Jetson.

## Tests
- `python3 test/test_logic.py`: decision logic, no ROS needed.
- `test/ros_smoke_test.py`: fake VINS and position commands against a running bridge. It checks the content of the setpoints, the geofence, the jump limit, and that sending stops when vision or commands are lost.
- `test/sitl_flight_test.py`: ArduCopter SITL. It flies a 0.8 m square through the bridge and checks the geofence refusal, the 2 m jump refusal, and that the vehicle holds when commands stop.
  - SITL uses simulated GPS, so this test covers the command path only, not VINS → EKF3.
  - Passed on 2026-12-08 with Copter-4.5 SITL: waypoint errors 0.01–0.05 m, drift 0.01–0.02 m in the refusal and hold checks.
  ```bash
  docker build -f docker/Dockerfile.ardupilot_sitl -t ardupilot-sitl:copter-4.5 --network host docker/
  docker run -d --rm --network host --name ardupilot-sitl ardupilot-sitl:copter-4.5
  # in activeslam:noetic-mavros: roscore, then
  roslaunch mavros apm.launch fcu_url:=tcp://127.0.0.1:5760
  rosrun kr_ardupilot_bridge ardupilot_bridge.py ~odom:=/mavros/local_position/odom \
      ~position_cmd:=/test/position_cmd _forward_vision:=false
  python3 test/sitl_flight_test.py
  ```

**ArduPilot streams no telemetry until asked.** Call `/mavros/set_stream_rate` once after connecting, or set the `SRx_*` parameters of the telemetry port. Without it, `/mavros/local_position/odom` stays silent.

## ArduPilot setup (verify every name and value against the docs for your firmware version)
- **External nav into EKF3**
  - `VISO_TYPE` = MAVLink
  - `EK3_SRC1_POSXY`, `EK3_SRC1_VELXY`, `EK3_SRC1_YAW` = ExternalNav
  - `EK3_SRC1_POSZ` = ExternalNav or Baro
  - `GPS_TYPE` = 0 indoors
- **Camera offset and latency**
  - `VISO_POS_X/Y/Z`: camera position relative to the vehicle's centre of gravity
  - `VISO_DELAY_MS`: measured VINS latency; recent measurements had p50 of about 0.07–0.09 s
- **EKF origin**: with no GPS it must be set once, e.g. via `/mavros/global_position/set_gp_origin`.
- **Failsafes**
  - EKF failsafe (`FS_EKF_ACTION`) → LAND
  - GCS / companion loss
  - ArduPilot fence (`FENCE_*`) as a second layer behind the bridge's geofence
- **Guided limits**: `WPNAV_SPEED` etc. small for first flights.

## Open items before autonomous flight
1. **Frame of `position_cmd`.**
   - The bridge assumes the trackers command in the same frame that feeds EKF3 (VINS).
   - If the planner/trackers run on the SLAM-corrected pose, the command has to be transformed SLAM → VIO, otherwise an SLC correction (up to about 0.8 m seen on 2026-11-17) becomes a sudden target jump. `max_jump` refuses targets more than 1 m from the vehicle, but smaller jumps still get through.
2. **Flight launch.** A drone-mode launch still needs:
   - `trackers_manager` + `mav_services` (no `so3_control`)
   - the planner with `fsm/planning_only:=false`
   - this bridge
3. **Hardware.** Kalibr camera–IMU calibration on the airframe, and a vibration-damped camera mount.
