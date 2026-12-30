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
- Setpoints are sent only when **all** of these hold:
  - the flight mode is GUIDED (`required_mode`; `''` = any mode), so the bridge goes quiet the moment the pilot switches out of GUIDED
  - `position_cmd` is newer than `cmd_timeout` (0.2 s)
  - vision is newer than `vision_timeout` (0.3 s, measured by arrival time, so VINS latency counts)
  - the target is inside `geofence_min`..`geofence_max`
  - the target is within `max_jump` (1.0 m) of the vehicle
  - every value is finite
- **When forwarding stops in GUIDED, the bridge sends the last target with zero velocity for `hold_time` (1 s), then nothing.** ArduPilot does not simply hold after the last setpoint: with a velocity in it, GUIDED keeps moving the target along that velocity until `GUID_TIMEOUT` (3 s). In SITL (2026-12-29) a geofence refusal at 0.4 m/s still carried the vehicle 1.7 m past the fence before this was added. The hold target is forgotten when the mode leaves GUIDED, so switching back never flies the vehicle to an old point.
- `trackers_manager` has its own check: when the command is more than 0.7 m from the odometry it switches to its stopping policy and then **refuses every transition until it is restarted** (`hover` fails with "Critical safety entered"). It trips before the bridge's 1 m jump check. After a pilot takeover in which the vehicle moved more than 0.7 m, autonomy cannot be resumed: land and restart the launch.
- Velocity and acceleration feed-forward are scaled down to `max_speed` (0.5 m/s) and `max_accel`. This caps the feed-forward only: when the position target runs ahead the vehicle can go faster (1.03 m/s in SITL with `WPNAV_SPEED` 60). The planner's own limit (`max_vel`, which since 2026-12-29 also sets GCOPTER's `MaxVelMag`) keeps normal flight slow.
- Acceleration feed-forward is off by default (`use_accel:=false`).
- The reason for the current state is published on `~status` and logged whenever it changes.

## Run
```bash
roslaunch kr_ardupilot_bridge ardupilot_bridge.launch fcu_url:=/dev/ttyACM0:921600
# SITL:
roslaunch kr_ardupilot_bridge ardupilot_bridge.launch fcu_url:=udp://127.0.0.1:14550@
```
### Active SLAM without VINS, manual flight: `setup/fcu_odom_mapping.launch`
Runs the whole Active SLAM stack on the drone with VINS off: camera, SLAM, semantics, point clouds, SLC candidates, and the planner in planning-only mode.

`scripts/fcu_odom_as_vins.py` takes the flight controller's GPS/compass EKF pose (`/mavros/local_position/odom`) and republishes it as `/vins_estimator/odometry` and `/vins_estimator/imu_propagate`, in VINS's exact conventions:
- frame ids `world`/`world`
- orientation of the camera IMU optical frame
- origin at the **take-off point**: nothing is published until the first arming, and the origin is kept across disarm and re-arm (`~origin_on_arm`)
- optical x along world +x at start
- velocity in the world frame

So the rest of the stack runs unchanged.

Safety:
- **Nothing is sent to the flight controller.** There is no bridge and no trackers, and the planner is in `planning_only` mode.
- The pilot flies in LOITER or ALT_HOLD as usual.

Limits:
- The flight controller needs an EKF position, which means GPS lock outdoors.
- Map quality is limited by GPS accuracy, about 1 m.

```bash
docker/run.sh   # then, inside the container:
roslaunch setup/fcu_odom_mapping.launch fcu_url:=/dev/ttyACM0:115200   # gcs_url:=udp://@<laptop-ip>:14550 for QGC
```
- `record:=true` (default) writes `setup/flight_runs/fcu_odom_mapping_*.bag`: odometry, MAVROS state, GPS, SLAM odometry, and the SLC chain (cuboids, range-bearing, SLAM landmarks and trajectory, SLC candidates).
- `camera_mount_rpy` and `camera_offset` describe the camera's mounting on the body.
- Map box, from the take-off point (`config/mapper_flight.yaml`):
  - x from −15 to 15 m (handheld: ±8 m)
  - y from −3 to 30 m, with +y the camera's forward direction at take-off
  - z up to 4 m (handheld `mapper_sunny.yaml` stops at 2 m)
- `slc_floor_height:=10` keeps a 0–4 m flight on one SLC "floor". The default of 3.5 m would split the flight in two.
- Planner goals stay in a flight height band, 0.8–2.0 m above the take-off point by default (1.5–3.0 m until 2026-12-16; the 2026-12-10 flight had a median height of 0.7 m) (`handheld_height_limit`, `handheld_z_min`, `handheld_z_max`, `handheld_z_samples`):
  - An SLC goal is a past pose, and `loop_closure_submap_node` prefers the oldest one near the object cluster, often from the climb after take-off. On 2026-12-10, with no band, the guide asked for a 2.3 m descent to an SLC goal. With the band, SLC goals are clamped into it.
  - Frontier viewpoints are sampled at `handheld_z_samples` heights in the band, instead of at the frontier's own height (at least 0.9 m).
  - `handheld_height_limit:=false` restores the original behaviour.
- The planner's automatic mode starts **at arming** and pauses at disarm (`scripts/planner_enable_on_arm.py`, `auto_enable_planner:=true` by default). It calls `/exploration_node/handheld_enable`, retrying until the planner accepts. Before 2026-12-10 nothing called it, so the planner never produced goals in flight.
- The direction to the current goal (relative to the nose, with distance, turn and height) is not shown by the launch. Run it in a second terminal: `docker/run.sh`, then `python3 setup/handheld_direction_guide.py` after sourcing `setup/source_active_slam.bash`. The goal is also the orange arrow in RViz.
- SITL check of the auto-enable on 2026-12-10, with the live D435i: no planner status before arming; at arming "已啟用" followed by routes within 2 s; "自動規劃已暫停" about 5 s after disarm.

#### Watching from a laptop (RViz off the Jetson)
RViz on the Orin NX slows down as the map grows (1 fps late in the 2026-12-10 flight) and shares the CPU with SLAM. To watch from an Ubuntu 20.04 laptop with ROS Noetic on the same Wi-Fi or hotspot:

1. Jetson, inside the container (`docker/run.sh`): `setup/start_fcu_flight.sh` (extra `roslaunch` args are passed on, e.g. `fcu_url:=...`). It sets `ROS_IP` to the Jetson's network address, starts `fcu_odom_mapping.launch` with `start_rviz:=false`, and prints the laptop command. `setup/start_fcu_flight.sh --guide` runs the direction guide with the same settings. `setup/start_fcu_flight.sh --handheld` (= `handheld_test:=true`) is a walking test without arming: origin at the first pose after start, planner on at start, goal heights 0.8-1.8 m. Start it only once the GPS is steady; on 2026-12-16 a site between buildings jumped about 25 m in 30 s with 12 satellites and eph 0.8 m, which put the pose outside the map box.
2. Laptop, once: `scp -r jetson@<jetson-ip>:<repo>/setup/laptop ~/activeslam_laptop` and `sudo apt install ros-noetic-image-transport-plugins`.
3. Laptop: `~/activeslam_laptop/laptop_rviz.sh <jetson-ip>` (RViz), `--guide` (direction guide), `--check` (connection and topic rates only), `--port N` if the master is not on 11311.

   Ubuntu 22.04 or newer (no Noetic packages): install Docker and use `~/activeslam_laptop/laptop_docker.sh` with the same arguments; skip the `apt install`. The first run creates a container `noetic-laptop` from `osrf/ros:noetic-desktop` (about 3 GB, needs internet) with host networking and X11, installs the image plugins, and later runs reuse it. NVIDIA GPUs are used through nvidia-container-toolkit when present, otherwise `/dev/dri`. `--shell` opens bash in the container, `--remove` deletes it. Tested on 2026-12-15 on the Jetson (SITL, `ACTIVESLAM_LAPTOP_IMAGE=activeslam:noetic-mavros` since the osrf image is amd64-oriented): `--check`, `--guide` and RViz worked; the GPU fallback path ran because the Jetson rejects `--gpus`.

Why `ROS_IP` matters: without it the Jetson's nodes advertise the hostname `yahboom`. The laptop then lists topics but receives no data; `laptop_rviz.sh` reports this case. The laptop config `setup/laptop/real_robot_laptop.rviz` is `real_robot.rviz` with the image panels on compressed transport and the growing segmentation cloud and two unused maps off; the Jetson-only `PolyhedronArray` plugin is removed.

Tested on 2026-12-15 with SITL as the FC, no camera, and a separate Noetic container as the laptop: `--check` connected (`/mavros/state` 1.4 Hz, `occupancy_global` 4.3 Hz), the wrong-port case reported the master unreachable, the guide received the pose after arming, and RViz ran 40 s with the laptop config without errors. Not yet tried from a real laptop over Wi-Fi.

Smoke test on 2026-12-09, with SITL as the flight controller and the live D435i:
- All 14 nodes started.
- `/vins_estimator/odometry` and `/vins_estimator/imu_propagate` ran at 30 Hz, with frame `world/world`, start position 0 and roll −89.9° (optical).
- SLAM `high_freq_odom` ran at 5 Hz, and depth at 30 Hz.

First real flight on 2026-12-09:
- 44 s armed in LOITER, about 20 m flown, no node died.
- The origin was then set on the first pose. It ended up about 35 m from the take-off point, either from EKF movement after power-up or from the vehicle being carried. The whole flight was outside the planner's map box, so there was no map and no planner output.
- Since then, the origin is latched at arming. SITL check: 0 messages before arming, the first pose after arming is (0, 0, 0), and after a 2 m takeoff the pose is (−0.03, 0.03, 1.99).

### Autonomous exploration on GPS (stage 2): `setup/fcu_odom_autonomous.launch`
Sensing as in `fcu_odom_mapping.launch` (no VINS, `fcu_odom_as_vins.py`), control as in `flight_ardupilot.launch` (planner `planning_only:=false`, `control.launch`). The EKF keeps GPS.
- The bridge runs with `frame:=fcu_origin` and `forward_vision:=false`. The planner and trackers work in `fcu_odom_as_vins`' world (origin = camera at the first arming, x = camera right axis then), not the FC's local ENU frame. `fcu_odom_as_vins` publishes that origin on `~origin` (latched), and the bridge converts each setpoint back with it and `camera_offset` (`logic.vins_to_fcu`). Nothing is sent before the origin arrives. Sending vision_pose would feed the FC its own GPS pose back, so it is off.
- Freshness is checked on `fcu_odom_as_vins`' output (`/vins_estimator/odometry_body`).
- Defaults: planner `max_vel` 0.5, bridge `max_speed` 0.6, geofence x ±5 m, y −2..8 m, z 0.5..2.5 m, goals 1.0–2.0 m high.
- Obstacle margins: GCOPTER's corridor ignores the map's `inflation_xy` and grows the raw occupancy by `DilateRadius` in whole voxels (default 0.2 m = 1 voxel, which left 0.09 m to a box in SITL). This launch sets `DilateRadius` 0.75 (`obstacle_margin`, at least 0.5 m), `inflation_xy` 0.5, and a no-flight zone below the take-off height as a floor.
- Procedure: GPS check; pilot arms and takes off in LOITER, switches to GUIDED; `rosservice call /quadrotor/tracker_services/hover`; `rosservice call /quadrotor/tracker_services/start_exploration`. Switch out of GUIDED to take over (then land and restart, see the tracker safety above).
- SITL (stage 2a): `setup/sitl_gps/README.md`. A fake depth camera renders a simulated room from the pose; the tests check the frame conversion with a 30° home heading, the mode gate, geofence, jump and stale-input stops, speed, three full explorations and a planner crash.

### Drone-mode exploration: `setup/flight_ardupilot.launch`
Starts the camera, VINS and the SLAM stack; the planner with `planning_only:=false`; and `launch/control.launch`, which runs:
- `trackers_manager`, using VINS `imu_propagate` as odometry
- `tracker_services.py`, which replaces `mav_services`. That node runs its own arm and takeoff state machine, which conflicts with ArduPilot.
- this bridge and MAVROS

Planner commands are in the VIO frame: trajectories start at the VINS position, and SLAM-frame goals go through `compensateDrift()` with `drift_compensation:=true`.

**VINS body frame.** With the D435i config (`body_T_cam0` = identity, IMU `/camera/imu`), VINS reports the pose of the camera IMU **optical** frame: x right, y down, z forward. A handheld bag from 2026-12-07 showed:
- roll median −89°
- the heading of body x is 90° off the walking direction

Passed on as is, EKF3 heading would be 90° wrong, and so would the planner's yaw (`atan2` of body x).

`scripts/vins_body_odom.py` republishes both VINS topics in the vehicle body frame FLU (x forward, y left, z up). After conversion, the same bag gives roll −0.4°.

| Raw topic | Body-frame topic | Used by |
|---|---|---|
| `/vins_estimator/odometry` | `/vins_estimator/odometry_body` | EKF3 vision pose, `tracker_services`, planner `/odom_vio` |
| `/vins_estimator/imu_propagate` | `/vins_estimator/imu_propagate_body` | `trackers_manager` |

- The SLAM side keeps the raw topics. `ActiveSlamInputNode` already does the same conversion.
- Position stays at the camera IMU. Set `VISO_POS_X/Y/Z` to its offset from the centre of gravity.
- For a tilted camera, set `camera_mount_rpy` on the flight launch. Example: `[0, 0.26, 0]` is 15° tilted down.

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
- `python3 test/test_frames.py`: VINS optical → body conversion, including a tilted mount, with no ROS needed.
- `test/ros_smoke_test.py` (start the bridge with `_required_mode:=''`, there is no FC): fake VINS and position commands against a running bridge. It checks the content of the setpoints, the geofence, the jump limit, and that sending stops when vision or commands are lost.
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

- `test/sitl_extnav_test.py`: tests VINS → EKF3 with no GPS.
  - SITL runs with `test/sitl/extnav.parm`: GPS off; EKF3 position, height and yaw come from ExternalNav.
  - `test/fake_vins.py` turns SITL ground truth (`SIM_STATE`) into `/vins_estimator/odometry`, with the orientation in the camera IMU optical frame like the real config. It adds 80 ms latency, 1 cm noise and a 0.6 rad heading offset, because a real VINS world frame does not point north.
  - `vins_body_odom.py` converts that to `/vins_estimator/odometry_body`. The bridge forwards it to `/mavros/vision_pose/pose`, and the trackers use it too, wired the same as in the flight launch. `test/sitl/extnav_sitl.launch` starts the rig.
  - The test checks:
    - raw VINS roll is about −90° and body-frame roll is about 0
    - the EKF origin is set
    - EKF3 converges to the vision pose
    - home is set
    - the vehicle arms without GPS
    - takeoff, hover and a 0.8 m LineTracker goal in the rotated VINS frame
    - EKF stays close to vision during flight
    - when VINS stops, the bridge stops and the EKF failsafe switches to LAND
  - Passed on 2026-12-08:
    - EKF vs vision: 0.06 m and 0.002 rad at most in flight
    - hover drift 0.03 m, goal error 0.02 m
    - bridge stopped 0.4 s after VINS loss; LAND after 8 s
    - Rerun with optical-frame VINS and the conversion: all PASS; EKF vs vision 0.07 m and 0.002 rad at most, goal error 0.04 m
  - Not covered: real VINS quality (drift, jumps, latency spikes) and vibration.
  ```bash
  docker run -d --rm --network host --name ardupilot-sitl -v $PWD/test/sitl:/extnav:ro \
      --entrypoint /ardupilot/build/sitl/bin/arducopter ardupilot-sitl:copter-4.5 --model quad \
      --defaults /ardupilot/Tools/autotest/default_params/copter.parm,/extnav/extnav.parm -I0
  roslaunch $(rospack find kr_ardupilot_bridge)/test/sitl/extnav_sitl.launch
  python3 test/sitl_extnav_test.py
  ```

**ArduPilot streams no telemetry until asked.** Call `/mavros/set_stream_rate` once after connecting, or set the `SRx_*` parameters of the telemetry port. Without it, `/mavros/local_position/odom` stays silent.

## ArduPilot setup (verify every name and value against the docs for your firmware version)
- **External nav into EKF3**: start from `test/sitl/extnav.parm`, which passed in SITL on Copter 4.5:
  - `VISO_TYPE` = 1 (MAVLink)
  - `EK3_SRC1_POSXY`, `EK3_SRC1_POSZ`, `EK3_SRC1_YAW` = 6 (ExternalNav)
  - `EK3_SRC1_VELXY`, `EK3_SRC1_VELZ` = 0, because the bridge sends pose only
  - `GPS_TYPE` = 0
  - `COMPASS_USE*` = 0, because yaw comes from VINS
- **Camera offset and latency**
  - `VISO_POS_X/Y/Z`: position of the D435i IMU relative to the vehicle's centre of gravity, in metres, body FRD (x forward, y right, z down). These only appear after `VISO_TYPE` is set and the FC rebooted.
  - `VISO_DELAY_MS`: measured VINS latency; recent measurements had p50 of about 0.07–0.09 s
- **EKF origin and home**: with no GPS, set both after every boot, before arming. Without home, arming fails with `AHRS: waiting for home`.
  ```bash
  rostopic pub -r 2 /mavros/global_position/set_gp_origin geographic_msgs/GeoPointStamped \
      '{position: {latitude: -35.363261, longitude: 149.165230, altitude: 584.0}}'   # Ctrl-C once /mavros/global_position/gp_origin appears
  rosservice call /mavros/cmd/set_home "{current_gps: true}"
  ```
  Any coordinates work for the origin. Publish it repeatedly, because a single message can be lost before the subscriber connects.
  - Home must use `current_gps: true`. Do **not** pass the origin coordinates.
  - MAVROS converts the origin altitude to ellipsoid height but does not convert home's. In SITL, a home given with the origin coordinates ended up about 20 m off in z, and a 1 m takeoff climbed to about 20 m.
- **Failsafes**
  - EKF failsafe (`FS_EKF_ACTION`) → LAND
  - GCS / companion loss
  - ArduPilot fence (`FENCE_*`) as a second layer behind the bridge's geofence
- **Guided limits**: `WPNAV_SPEED` etc. small for first flights.

## Open items before autonomous flight
1. **VINS → EKF3 is tested only with a fake VINS in SITL.** On the real vehicle, in this order:
   1. **Props off.** Carry the vehicle around a 2 m square and turn it 90°. `/mavros/local_position/pose` should follow `/vins_estimator/odometry`. Unplug the camera or stop VINS, and the EKF failsafe should trigger.
   2. **Low LOITER on a tether.** LOITER uses EKF position only, with no companion commands.
   3. **GUIDED**: call `hover`, then a short LineTracker goal.
2. **The full planner in drone mode has flown only in GPS SITL** (`setup/sitl_gps`, 2026-12-29), with a fake depth camera and no semantics. That found and fixed a planner crash (stale COP result, `getPathForRefinedTour`) and the ignored speed limit. Not yet with VINS (`flight_ardupilot.launch`).
3. **Hardware.** Kalibr camera–IMU calibration on the airframe, and a vibration-damped camera mount.
