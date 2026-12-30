#!/usr/bin/env python3
"""Stage 2a SITL: one complete autonomous exploration of the simulated room (FLIGHT_STAGE_PLAN 2a-1).

Needs SITL (start_sitl.sh) and setup/sitl_gps/gps_sitl.launch running (fresh: the planner
keeps its map). The test plays the pilot: GUIDED, arm, take off, hover, start_exploration, then
waits for the planner to report FINISH (no frontiers left) and lands.
Pass/fail: finished within --timeout; no EMERGENCY_STOP; vehicle never closer than
--min-clearance to an obstacle and never outside the geofence; setpoint speed <= max_speed.
--kill-planner-after S: kill exploration_node S seconds into the exploration and check that the
vehicle hovers (FLIGHT_STAGE_PLAN 2a-2 "規劃器關掉或當掉 → 飛機懸停"); the run then ends there.
"""
import argparse
import math
import subprocess
import sys

import rospy

from sitl_common import NS, Rig

ap = argparse.ArgumentParser()
ap.add_argument('--timeout', type=float, default=900.0)
ap.add_argument('--min-clearance', type=float, default=0.3, help='vehicle centre to obstacle, m')
ap.add_argument('--fence-min', type=float, nargs=3, default=[-5.5, -1.5, 0.5])
ap.add_argument('--fence-max', type=float, nargs=3, default=[5.5, 9.5, 2.6])
ap.add_argument('--max-speed', type=float, default=0.6)
ap.add_argument('--kill-planner-after', type=float, default=0.0)
ap.add_argument('--max-stuck', type=float, default=120.0,
                help='longest time the vehicle may stay within 0.5 m of one place, s')
args = ap.parse_args(rospy.myargv()[1:])

rig = Rig('sitl_gps_explore_test')
ok = rig.arm_and_takeoff(1.5)
rig.check('take-off (pilot stand-in)', ok)
if not ok:
    sys.exit(rig.summary())
rospy.sleep(2.0)
res = rig.hover_srv()
rospy.sleep(2.0)
rig.check('hover', res.success and rig.bridge.startswith('ok'), res.message)
res = rig.explore_srv()
rig.check('start_exploration', res.success, res.message)
t0 = rospy.get_time()

path_len = 0.0
last = rig.vins_pos()
min_clear, min_clear_at = float('inf'), None
fence_out = 0
max_speed = 0.0
speed_samples = fast_samples = 0
finished = emergency = False
stuck_at, stuck_since, max_stuck = None, t0, 0.0
next_print = t0
killed = False
while not rospy.is_shutdown():
    now = rospy.get_time()
    if now - t0 > args.timeout:
        break
    p = rig.vins_pos()
    path_len += math.sqrt(sum((a - b) ** 2 for a, b in zip(p, last)))
    last = p
    c = rig.clearance(p)
    if c < min_clear:
        min_clear, min_clear_at = c, p
    if any(p[i] < args.fence_min[i] - 0.2 or p[i] > args.fence_max[i] + 0.2 for i in range(3)):
        fence_out += 1
    # "Finished" alone is not enough: the planner also finishes when it has given up every
    # frontier while hovering in one place (SITL 2026-12-30: 6 minutes at one spot, then FINISH).
    if stuck_at is None or math.sqrt(sum((a - b) ** 2 for a, b in zip(p, stuck_at))) > 0.5:
        stuck_at, stuck_since = p, now
    max_stuck = max(max_stuck, now - stuck_since)
    t = rig.fcu.twist.twist.linear
    speed = math.sqrt(t.x ** 2 + t.y ** 2 + t.z ** 2)
    max_speed = max(max_speed, speed)
    speed_samples += 1
    fast_samples += speed > args.max_speed + 0.1
    msgs = [m for (s, m) in rig.fsm if s >= t0]
    if any('EMERGENCY_STOP' in m for m in msgs):
        emergency = True
    if any('to FINISH' in m or 'state: FINISH' in m for m in msgs):
        finished = True
        break
    if args.kill_planner_after and not killed and now - t0 > args.kill_planner_after:
        print('killing /exploration_node at (%.2f %.2f %.2f), bridge: %s' % (p + (rig.bridge,)))
        subprocess.call(['rosnode', 'kill', '/exploration_node'])
        killed = True
        rospy.sleep(5.0)   # the trajectory already sent may still finish
        dxy, dz = rig.hold_drift(15.0)
        rig.check('planner killed: vehicle hovers (15 s)', dxy < 0.3 and dz < 0.3,
                  'drift %.2f m xy, %.2f m z, mode %s, bridge: %s' % (dxy, dz, rig.state.mode, rig.bridge))
        rig.land()
        sys.exit(rig.summary())
    if now >= next_print:
        print('  %4.0f s  pos (%5.2f %5.2f %4.2f)  path %5.1f m  clearance %.2f  fsm: %s  bridge: %s'
              % ((now - t0,) + p + (path_len, c, msgs[-1] if msgs else '-', rig.bridge)))
        next_print = now + 10.0
    rospy.sleep(0.1)

duration = rospy.get_time() - t0
sp_v = [math.sqrt(m.velocity.x ** 2 + m.velocity.y ** 2 + m.velocity.z ** 2) for m in rig.setpoints_since(t0)]
refusals = {}
for (s, text) in rig.bridge_log:
    if s >= t0 and not text.startswith('ok'):
        key = text.split(' (')[0].split('=')[0]
        refusals[key] = refusals.get(key, 0) + 1

rig.check('exploration finished (no frontiers)', finished, '%.0f s, path %.1f m' % (duration, path_len))
rig.check('no EMERGENCY_STOP', not emergency)
rig.check('never stuck in one place > %.0f s' % args.max_stuck, max_stuck <= args.max_stuck,
          'longest %.0f s within 0.5 m' % max_stuck)
rig.check('clearance to obstacles >= %.2f m' % args.min_clearance, min_clear >= args.min_clearance,
          'min %.2f m at (%.2f %.2f %.2f)' % ((min_clear,) + tuple(min_clear_at or (0, 0, 0))))
rig.check('vehicle inside geofence', fence_out == 0, '%d samples outside' % fence_out)
rig.check('setpoint speed <= max_speed', bool(sp_v) and max(sp_v) <= args.max_speed + 1e-3,
          'max setpoint %.2f m/s, max ground speed %.2f m/s' % (max(sp_v) if sp_v else -1, max_speed))
fast_share = 100.0 * fast_samples / max(speed_samples, 1)
rig.check('ground speed > %.1f m/s under 5%% of the time' % (args.max_speed + 0.1), fast_share < 5.0,
          '%.1f%% of the time, max %.2f m/s' % (fast_share, max_speed))
print('bridge refusals during exploration: %s' % (refusals or 'none'))
rig.hover_srv()
rospy.sleep(2.0)
rig.land()
sys.exit(rig.summary())
