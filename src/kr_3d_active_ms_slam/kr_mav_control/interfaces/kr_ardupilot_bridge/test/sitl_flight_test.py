#!/usr/bin/env python3
"""SITL flight test of kr_ardupilot_bridge (simulation only).

Expects: ArduCopter SITL, mavros (apm.launch) and the bridge running with
  ~odom:=/mavros/local_position/odom  forward_vision:=false  ~position_cmd:=/test/position_cmd
In SITL the EKF uses simulated GPS, so the bridge's vision input is the EKF
odometry and nothing is sent to vision_pose. This checks the command path:
PositionCommand -> bridge -> setpoint_raw/local -> ArduPilot GUIDED.

The test itself (standing in for the pilot) switches to GUIDED, arms and takes off.
"""
import math
import sys
import rospy
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, CommandTOL, SetMode, StreamRate
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from kr_mav_msgs.msg import PositionCommand

rospy.init_node('sitl_flight_test')
state, odom, status = State(), None, ['']


def on_odom(m):
    global odom
    odom = m


rospy.Subscriber('/mavros/state', State, lambda m: globals().__setitem__('state', m))
rospy.Subscriber('/mavros/local_position/odom', Odometry, on_odom)
rospy.Subscriber('/ardupilot_bridge/status', String, lambda m: status.__setitem__(0, m.data))
cmd_pub = rospy.Publisher('/test/position_cmd', PositionCommand, queue_size=10)
set_mode = rospy.ServiceProxy('/mavros/set_mode', SetMode)
arm = rospy.ServiceProxy('/mavros/cmd/arming', CommandBool)
takeoff = rospy.ServiceProxy('/mavros/cmd/takeoff', CommandTOL)
results = []


def pos():
    p = odom.pose.pose.position
    return (p.x, p.y, p.z)


def wait(cond, timeout, what):
    end = rospy.get_time() + timeout
    while not rospy.is_shutdown() and rospy.get_time() < end:
        if cond():
            return True
        rospy.sleep(0.2)
    print('TIMEOUT waiting for ' + what)
    return False


def fly_to(target, seconds, yaw=0.0):
    """Stream PositionCommand at 30 Hz for `seconds`; return final position."""
    r = rospy.Rate(30)
    end = rospy.get_time() + seconds
    while rospy.get_time() < end and not rospy.is_shutdown():
        c = PositionCommand()
        c.header.stamp = rospy.Time.now()
        c.header.frame_id = 'map'
        c.position.x, c.position.y, c.position.z = target
        c.yaw = yaw
        cmd_pub.publish(c)
        r.sleep()
    return pos()


def check(name, ok, detail):
    results.append((name, ok))
    print('%-34s %s  %s' % (name, 'PASS' if ok else 'FAIL', detail))


services_ok = True
for srv in ('/mavros/set_mode', '/mavros/cmd/arming', '/mavros/cmd/takeoff', '/mavros/set_stream_rate'):
    try:
        rospy.wait_for_service(srv, timeout=60)
    except rospy.ROSException:
        services_ok = False
# ArduPilot only streams telemetry (incl. LOCAL_POSITION_NED) after it is requested.
if services_ok and wait(lambda: state.connected, 60, 'FCU connection'):
    rospy.ServiceProxy('/mavros/set_stream_rate', StreamRate)(stream_id=0, message_rate=20, on_off=True)
if not services_ok or not wait(lambda: state.connected and odom is not None, 90, 'FCU connection + odometry'):
    sys.exit(2)
print('connected, mode %s' % state.mode)

# EKF/GPS need a while in SITL before arming is allowed.
armed = False
end = rospy.get_time() + 180
while rospy.get_time() < end and not armed:
    set_mode(custom_mode='GUIDED')
    rospy.sleep(1.0)
    if state.mode == 'GUIDED' and arm(True).success:
        armed = wait(lambda: state.armed, 5, 'armed')
    else:
        rospy.sleep(3.0)
if not armed:
    print('could not arm (mode %s)' % state.mode)
    sys.exit(2)
takeoff(altitude=1.0, latitude=0, longitude=0, min_pitch=0, yaw=0)
wait(lambda: pos()[2] > 0.9, 30, 'takeoff to 1 m')
home = pos()
print('airborne at (%.2f, %.2f, %.2f)' % home)

# 1. A 1 m square through the bridge.
x0, y0 = home[0], home[1]
for i, (dx, dy) in enumerate([(0.8, 0.0), (0.8, 0.8), (0.0, 0.8), (0.0, 0.0)]):
    tgt = (x0 + dx, y0 + dy, 1.2)
    p = fly_to(tgt, 6.0, yaw=0.0)
    err = math.dist(p, tgt)
    check('waypoint %d (%.1f,%.1f,1.2)' % (i + 1, tgt[0], tgt[1]), err < 0.25,
          'error %.2f m, bridge: %s' % (err, status[0]))

# 2. Geofence: target outside the fence must be refused, vehicle holds.
before = pos()
p = fly_to((x0, y0 + 10.0, 1.2), 4.0)
moved = math.dist(p, before)
check('geofence target refused', moved < 0.3 and 'geofence' in status[0],
      'moved %.2f m, bridge: %s' % (moved, status[0]))

# 3. Jump: target 2 m away (inside fence) must be refused.
before = pos()
p = fly_to((before[0] + 2.0, before[1], 1.2), 4.0)
moved = math.dist(p, before)
check('2 m jump refused', moved < 0.3 and 'from vehicle' in status[0],
      'moved %.2f m, bridge: %s' % (moved, status[0]))

# 4. Commands stop: vehicle must hold its last target.
before = pos()
rospy.sleep(4.0)
moved = math.dist(pos(), before)
check('hold after commands stop', moved < 0.3, 'drift %.2f m, bridge: %s' % (moved, status[0]))

set_mode(custom_mode='LAND')
wait(lambda: not state.armed, 60, 'landed and disarmed')
print('PASS' if all(ok for _, ok in results) else 'FAIL')
sys.exit(0 if all(ok for _, ok in results) else 1)
