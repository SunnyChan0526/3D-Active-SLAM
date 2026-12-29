#!/usr/bin/env python3
"""Stage 2a SITL: safety behaviour of the GPS autonomous control chain (FLIGHT_STAGE_PLAN 2a-2, 2a-3).

Needs SITL and setup/sitl_gps/gps_sitl.launch freshly started (run_suite.sh does this per
scenario): trackers_manager's own safety latches for the rest of the run once it trips, so the
cases that trip it run last in their scenario. The test plays the pilot.

--scenario frame
  nothing sent before hover; planner world origin reaches the bridge; hover holds;
  goals in the planner world end where they should in both frames (home heading 30 deg);
  LOITER (pilot takeover) stops the setpoints at once and the vehicle stays; back in GUIDED
  they resume; a goal beyond the geofence stops the vehicle at the fence.
--scenario speed
  the tracker asks 1.0 m/s: setpoints <= bridge max_speed; the vehicle goes faster only briefly
  (WPNAV_SPEED does not cap it) until the tracker's own safety (command > 0.7 m from odometry)
  stops it, and the vehicle holds;
  trackers_manager killed: setpoints stop, vehicle hovers;
  a command 2 m from the vehicle (published here, trackers gone) is refused by the bridge's
  1 m jump check, one 0.4 m away is flown.
--scenario vision
  fcu_odom_as_vins killed (no GPS pose for the planner): setpoints stop, vehicle hovers.
"""
import argparse
import math
import subprocess
import sys

import actionlib
import rospy
from kr_mav_msgs.msg import PositionCommand
from kr_tracker_msgs.msg import LineTrackerAction, LineTrackerGoal

from sitl_common import NS, Rig, dist, vins_to_fcu

ap = argparse.ArgumentParser()
ap.add_argument('--scenario', choices=['frame', 'speed', 'vision'], required=True)
ap.add_argument('--max-speed', type=float, default=0.6, help='bridge max_speed')
ap.add_argument('--fence-x', type=float, default=5.5)
args = ap.parse_args(rospy.myargv()[1:])

rig = Rig('sitl_gps_safety_test')
line = actionlib.SimpleActionClient(NS + '/trackers_manager/line_tracker_min_jerk/LineTracker', LineTrackerAction)
line.wait_for_server(rospy.Duration(30))


def vins_yaw():
    q = rig.vins.pose.pose.orientation
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def goto(p, v=0.4, a=0.5, wait=True, timeout=40):
    line.send_goal(LineTrackerGoal(x=p[0], y=p[1], z=p[2], yaw=vins_yaw(), v_des=v, a_des=a, relative=False))
    if wait:
        line.wait_for_result(rospy.Duration(timeout))
        rospy.sleep(2.0)


def bridge_since(t, text):
    return [s for (ts, s) in rig.bridge_log if ts >= t and text in s]


def stale_check(what, t_kill):
    # The bridge notices after its timeout (0.2 / 0.3 s), then sends ~hold_time (1 s) of hold setpoints.
    rospy.sleep(2.5)
    after = [s for (s, _) in rig.setpoints if s >= t_kill]
    held = [m for m in rig.setpoints_since(t_kill) if m.velocity.x == m.velocity.y == m.velocity.z == 0.0]
    stale = [ts for (ts, text) in rig.bridge_log if ts >= t_kill and 'stale' in text]
    t_stale = stale[0] if stale else t_kill
    rig.check('%s lost: setpoints stop after a hold' % what,
              bool(stale) and len(rig.setpoints_since(t_stale + 1.3)) == 0 and 'stale' in rig.bridge,
              'bridge stale %.2f s after the kill, last setpoint %.2f s after that, %d hold setpoints, bridge: %s'
              % (t_stale - t_kill, (max(after) - t_stale) if after else 0.0, len(held), rig.bridge))
    dxy, dz = rig.hold_drift(10.0)
    rig.check('%s lost: vehicle hovers (10 s)' % what, dxy < 0.3 and dz < 0.3,
              'drift %.2f m xy, %.2f m z, mode %s' % (dxy, dz, rig.state.mode))


# common start -------------------------------------------------------------------------------
t0 = rospy.get_time()
ok = rig.arm_and_takeoff(1.5)
rig.check('take-off (pilot stand-in)', ok)
if not ok:
    sys.exit(rig.summary())
rospy.sleep(2.0)
rig.check('nothing sent before hover', len(rig.setpoints_since(t0)) == 0,
          '%d setpoints, bridge: %s' % (len(rig.setpoints_since(t0)), rig.bridge))
if rig.origin is not None:
    o_pos, o_yaw = rig.origin_tuple()
    rig.check('origin from fcu_odom_as_vins', True, '(%.2f %.2f %.2f) yaw %.1f deg' % (o_pos + (math.degrees(o_yaw),)))
else:
    rig.check('origin from fcu_odom_as_vins', False, 'none')
res = rig.hover_srv()
rospy.sleep(1.0)
rig.check('hover accepted, bridge ok', res.success and rig.bridge.startswith('ok'), res.message)
dxy, dz = rig.hold_drift(5.0)
rig.check('hover holds (5 s)', dxy < 0.3 and dz < 0.3, 'drift %.2f m xy, %.2f m z' % (dxy, dz))
start = rig.vins_pos()

if args.scenario == 'frame':
    offset = rospy.get_param('/ardupilot_bridge/camera_offset', [0, 0, 0])
    for name, offs in (('+x', (1.0, 0.0, 0.0)), ('+y', (0.0, 1.0, 0.0)), ('-x -y up', (-1.0, -1.0, 0.3))):
        goal = tuple(s + o for s, o in zip(rig.vins_pos(), offs))
        goto(goal)
        o_pos, o_yaw = rig.origin_tuple()
        expect = vins_to_fcu({'pos': goal, 'vel': (0, 0, 0), 'acc': (0, 0, 0), 'yaw': vins_yaw()},
                             o_pos, o_yaw, offset)['pos']
        err, err_fcu = dist(rig.vins_pos(), goal), dist(rig.fcu_pos(), expect)
        rig.check('goal %s in planner world' % name, err < 0.2 and err_fcu < 0.2,
                  'error %.2f m (planner world), %.2f m (FC frame)' % (err, err_fcu))

    # pilot takes over in LOITER, sticks centred, then gives control back
    rig.rc_sticks_centred(True)
    rospy.sleep(0.5)
    rig.set_mode('LOITER')
    t_mode = rospy.get_time()
    rospy.sleep(0.2)
    p_loiter = rig.fcu_pos()
    rospy.sleep(5.0)
    late = rig.setpoints_since(t_mode + 0.1)
    rig.check('LOITER: setpoints stop at once', len(late) == 0 and 'not GUIDED' in rig.bridge,
              '%d setpoints after the switch, bridge: %s' % (len(late), rig.bridge))
    rig.check('LOITER: vehicle stays (sticks centred)', dist(rig.fcu_pos(), p_loiter) < 0.3,
              'moved %.2f m' % dist(rig.fcu_pos(), p_loiter))
    rig.set_mode('GUIDED')
    rig.rc_sticks_centred(False)
    rospy.sleep(2.0)
    rig.check('back in GUIDED: setpoints resume', rig.bridge.startswith('ok') and
              len(rig.setpoints_since(rospy.get_time() - 1.0)) > 10, rig.bridge)

    # geofence (trips the tracker's safety at the end: last)
    t4 = rospy.get_time()
    p = rig.vins_pos()
    goto((args.fence_x + 1.5, p[1], p[2]), v=0.4, wait=False)
    rospy.sleep(25.0)
    fence = bridge_since(t4, 'outside geofence')
    x_now = rig.vins_pos()[0]
    rig.check('geofence: refused, vehicle stops at fence', bool(fence) and x_now < args.fence_x + 0.3,
              'vehicle x %.2f (fence %.1f), "%s"' % (x_now, args.fence_x, fence[0] if fence else rig.bridge))
    dxy, dz = rig.hold_drift(5.0)
    rig.check('geofence: vehicle holds', dxy < 0.3 and dz < 0.3, 'drift %.2f m xy, %.2f m z' % (dxy, dz))

elif args.scenario == 'speed':
    t3 = rospy.get_time()
    speeds = []
    goto((start[0] + 3.0, start[1] + 3.0, start[2]), v=1.0, a=0.8, wait=False)
    while rospy.get_time() < t3 + 20 and not rospy.is_shutdown():
        tw = rig.fcu.twist.twist.linear
        speeds.append(math.sqrt(tw.x ** 2 + tw.y ** 2 + tw.z ** 2))
        rospy.sleep(0.1)
    sp_v = [math.sqrt(m.velocity.x ** 2 + m.velocity.y ** 2 + m.velocity.z ** 2) for m in rig.setpoints_since(t3)]
    rig.check('speed: setpoints <= bridge max_speed', bool(sp_v) and max(sp_v) <= args.max_speed + 1e-3,
              'max %.2f m/s (tracker asked 1.0)' % (max(sp_v) if sp_v else -1))
    # WPNAV_SPEED does not cap GUIDED pos+vel setpoints: when the position target runs ahead, the
    # position correction adds to the feed-forward (1.03 m/s seen with WPNAV_SPEED 60). What must
    # hold is that the excess is short: the tracker's own safety stops a command > 0.7 m ahead.
    fast = 0.1 * sum(1 for v in speeds if v > args.max_speed + 0.1)
    rig.check('speed: above %.1f m/s for < 3 s' % (args.max_speed + 0.1), fast < 3.0,
              'max ground speed %.2f m/s, %.1f s above' % (max(speeds), fast))
    dxy, dz = rig.hold_drift(5.0)
    rig.check('speed: vehicle holds afterwards', dxy < 0.3 and dz < 0.3, 'drift %.2f m xy, %.2f m z' % (dxy, dz))

    t7 = rospy.get_time()
    subprocess.call(['rosnode', 'kill', NS + '/trackers_manager'])
    stale_check('position_cmd', t7)

    # bridge jump check, with the trackers gone
    pub = rospy.Publisher(NS + '/position_cmd', PositionCommand, queue_size=1)
    rospy.sleep(1.0)

    def publish_cmd(offset_xy, seconds):
        p = rig.vins_pos()
        c = PositionCommand()
        c.position.x, c.position.y, c.position.z = p[0] + offset_xy[0], p[1] + offset_xy[1], p[2]
        c.yaw = vins_yaw()
        end = rospy.get_time() + seconds
        while rospy.get_time() < end and not rospy.is_shutdown():
            c.header.stamp = rospy.Time.now()
            pub.publish(c)
            rospy.sleep(0.05)
        return (c.position.x, c.position.y, c.position.z)

    t5 = rospy.get_time()
    p_before = rig.vins_pos()
    publish_cmd((2.0, 0.0), 4.0)
    jump = bridge_since(t5, 'from vehicle')
    rig.check('jump: command 2 m away refused', bool(jump) and len(rig.setpoints_since(t5 + 0.2)) == 0
              and dist(rig.vins_pos(), p_before) < 0.3,
              '"%s", vehicle moved %.2f m' % (jump[0] if jump else rig.bridge, dist(rig.vins_pos(), p_before)))
    target = publish_cmd((0.0, 0.4), 6.0)
    rig.check('jump: command 0.4 m away flown', dist(rig.vins_pos(), target) < 0.15,
              'error %.2f m, bridge: %s' % (dist(rig.vins_pos(), target), rig.bridge))

elif args.scenario == 'vision':
    t7 = rospy.get_time()
    subprocess.call(['rosnode', 'kill', '/fcu_odom_as_vins'])
    stale_check('GPS pose (fcu_odom_as_vins)', t7)

rig.land()
sys.exit(rig.summary())
