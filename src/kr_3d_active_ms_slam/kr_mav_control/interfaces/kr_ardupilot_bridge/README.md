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
### Drone-mode exploration: `setup/flight_ardupilot.launch`
Starts the camera, VINS and the SLAM stack; the planner with `planning_only:=false`; and `launch/control.launch`, which runs:
- `trackers_manager`, using VINS `imu_propagate` as odometry
- `tracker_services.py`, which replaces `mav_services`. That node runs its own arm and takeoff state machine, which conflicts with ArduPilot.
- this bridge and MAVROS

Planner commands are in the VIO frame: trajectories start at the VINS position, and SLAM-frame goals go through `compensateDrift()` with `drift_compensation:=true`.

First-flight defaults:
- `max_vel` 0.5, `max_acc` 1.0
- bridge `max_speed` 0.6
- geofence ±3 m in x and y, 0.2–1.5 m in z

Nothing in the launch arms the vehicle or changes its mode. Procedure:
1. `roslaunch setup/flight_ardupilot.launch` (add `fcu_url:=...` if needed).
2. The pilot arms and takes off in LOITER or ALT_HOLD, then switches to GUIDED. ArduPilot holds position, because the bridge sends nothing until a tracker is active.
3. `rosservice call /quadrotor/tracker_services/hover`: LineTrackerMinJerk holds the current VINS pose.
4. `rosservice call /quadrotor/tracker_services/start_exploration`: publishes `/quadrotor/waypoints`, and the FSM leaves WAIT_TRIGGER.
   - For each trajectory, the planner sends a PolyTracker goal, then calls `tracker_services/poly_tracker`.
5. To abort, switch out of GUIDED on the RC.

`tracker_services` services (all `std_srvs/Trigger`):

| Service | Action |
|---|---|
| `~hover` | Holds the current pose with LineTrackerMinJerk |
| `~poly_tracker` | Transitions to PolyTracker. This is the planner's `srv_name`. It fails if no PolyTracker goal has been received yet. |
| `~start_exploration` | Publishes the FSM trigger |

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

- `test/sitl_tracker_test.py`: tests the whole `control.launch` chain against SITL. It checks:
  - nothing is sent before `hover`
  - `hover` holds position
  - a LineTracker goal (as in `msPlannerManager::goTo`)
  - a PolyTracker goal followed by the `poly_tracker` service, the same order as `publishTraj`
  - `start_exploration`

  Passed on 2026-12-08:
  - hold drift 0.03 m
  - line goal error 0.01 m
  - poly trajectory error 0.02 m
  ```bash
  roslaunch kr_ardupilot_bridge control.launch fcu_url:=tcp://127.0.0.1:5760 \
      tracker_odom_topic:=/mavros/local_position/odom vision_odom_topic:=/mavros/local_position/odom \
      forward_vision:=false
  python3 test/sitl_tracker_test.py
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
1. **VINS → EKF3 is untested.**
   - SITL uses GPS.
   - First real check: GUIDED hover, with a pilot ready on the RC.
   - Before that, confirm on the ground that the EKF3 pose follows VINS.
2. **The full planner in drone mode has not flown in SITL.** Only `control.launch` was tested; the planner needs the camera and VINS.
3. **Hardware.** Kalibr camera–IMU calibration on the airframe, and a vibration-damped camera mount.
