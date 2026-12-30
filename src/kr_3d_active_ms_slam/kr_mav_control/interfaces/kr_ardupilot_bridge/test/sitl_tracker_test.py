#!/usr/bin/env python3
"""SITL test of the flight_ardupilot.launch control chain (simulation only):

  tracker_services/hover -> trackers_manager (LineTrackerMinJerk) -> position_cmd
  -> ardupilot_bridge -> MAVROS -> ArduCopter SITL (GUIDED)

Then the planner's own calls: a LineTracker action goal (msPlannerManager::goTo),
the poly_tracker service (srv_name) and start_exploration (FSM trigger).

Expects SITL, mavros, the bridge (forward_vision:=false), /quadrotor/trackers_manager
and /quadrotor/tracker_services, all using /mavros/local_position/odom as odometry.
The test plays the pilot: GUIDED, arm, take off, and LAND at the end.
"""
import math
import sys
import actionlib
import rospy
from kr_tracker_msgs.msg import (LineTrackerAction, LineTrackerGoal, Polynomial, PolyTrackerAction,
                                 PolyTrackerGoal)
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, CommandTOL, SetMode, StreamRate
from nav_msgs.msg import Odometry, Path
from std_msgs.msg import String
from std_srvs.srv import Trigger
from kr_mav_msgs.msg import PositionCommand

rospy.init_node('sitl_tracker_test')
st = {'state': State(), 'odom': None, 'bridge': '', 'cmd': None, 'path': None}
rospy.Subscriber('/mavros/state', State, lambda m: st.__setitem__('state', m))
rospy.Subscriber('/mavros/local_position/odom', Odometry, lambda m: st.__setitem__('odom', m))
rospy.Subscriber('/ardupilot_bridge/status', String, lambda m: st.__setitem__('bridge', m.data))
rospy.Subscriber('/quadrotor/position_cmd', PositionCommand, lambda m: st.__setitem__('cmd', m))
rospy.Subscriber('/quadrotor/waypoints', Path, lambda m: st.__setitem__('path', m))
results = []


def pos():
    p = st['odom'].pose.pose.position
    return (p.x, p.y, p.z)


def wait(cond, timeout, what):
    end = rospy.get_time() + timeout
    while not rospy.is_shutdown() and rospy.get_time() < end:
        if cond():
            return True
        rospy.sleep(0.2)
    print('TIMEOUT waiting for ' + what)
    return False


def check(name, ok, detail):
    results.append(ok)
    print('%-36s %s  %s' % (name, 'PASS' if ok else 'FAIL', detail))


for srv in ('/mavros/set_mode', '/mavros/cmd/arming', '/mavros/cmd/takeoff', '/mavros/set_stream_rate',
            '/quadrotor/tracker_services/hover', '/quadrotor/tracker_services/poly_tracker',
            '/quadrotor/tracker_services/start_exploration'):
    rospy.wait_for_service(srv, timeout=90)
wait(lambda: st['state'].connected, 60, 'FCU')
rospy.ServiceProxy('/mavros/set_stream_rate', StreamRate)(stream_id=0, message_rate=20, on_off=True)
if not wait(lambda: st['odom'] is not None, 60, 'odometry'):
    sys.exit(2)

set_mode = rospy.ServiceProxy('/mavros/set_mode', SetMode)
arm = rospy.ServiceProxy('/mavros/cmd/arming', CommandBool)
hover = rospy.ServiceProxy('/quadrotor/tracker_services/hover', Trigger)
poly = rospy.ServiceProxy('/quadrotor/tracker_services/poly_tracker', Trigger)
start = rospy.ServiceProxy('/quadrotor/tracker_services/start_exploration', Trigger)

# Before any tracker is active the bridge must not send anything.
rospy.sleep(1.0)
check('no command before hover', st['cmd'] is None, 'bridge: %s' % st['bridge'])

armed = False
end = rospy.get_time() + 180
while rospy.get_time() < end and not armed:
    set_mode(custom_mode='GUIDED')
    rospy.sleep(1.0)
    if st['state'].mode == 'GUIDED' and arm(True).success:
        armed = wait(lambda: st['state'].armed, 5, 'armed')
    else:
        rospy.sleep(3.0)
if not armed:
    sys.exit(2)
rospy.ServiceProxy('/mavros/cmd/takeoff', CommandTOL)(altitude=1.0, latitude=0, longitude=0, min_pitch=0, yaw=0)
wait(lambda: pos()[2] > 0.9, 30, 'takeoff')
rospy.sleep(2.0)

# 1. hover: trackers hold the current position, the bridge forwards it.
before = pos()
r = hover()
wait(lambda: st['cmd'] is not None, 5, 'position_cmd')
rospy.sleep(4.0)
drift = math.dist(pos(), before)
check('hover service', r.success, r.message)
check('hold via trackers + bridge', drift < 0.3 and st['bridge'].startswith('ok'),
      'drift %.2f m, bridge: %s' % (drift, st['bridge']))

# 2. LineTracker goal, as msPlannerManager::goTo sends it.
client = actionlib.SimpleActionClient('/quadrotor/trackers_manager/line_tracker_min_jerk/LineTracker',
                                      LineTrackerAction)
client.wait_for_server(rospy.Duration(5))
p0 = pos()
goal = LineTrackerGoal(x=p0[0] + 0.8, y=p0[1], z=1.2, yaw=0.0, v_des=0.4, a_des=0.5, relative=False)
client.send_goal(goal)
client.wait_for_result(rospy.Duration(15))
rospy.sleep(3.0)
err = math.dist(pos(), (goal.x, goal.y, goal.z))
check('line tracker goal 0.8 m', err < 0.25, 'error %.2f m, bridge: %s' % (err, st['bridge']))

# 3. A PolyTracker trajectory, sent the way msExplorationFSM::publishTraj does:
#    goal first, then the srv_name service switches trackers. One quintic piece,
#    min-jerk straight line, coefficients in ascending powers of normalized time.
poly_client = actionlib.SimpleActionClient('/quadrotor/trackers_manager/poly_tracker/PolyTracker',
                                           PolyTrackerAction)
poly_client.wait_for_server(rospy.Duration(5))
p0 = pos()
p1 = (p0[0], p0[1] + 0.8, 1.2)
dur = 5.0
pg = PolyTrackerGoal()
pg.t_start = rospy.Time.now()
pg.order = 5
pg.set_yaw = False
pg.separate_yaw = False
for axis, seg in ((0, pg.seg_x), (1, pg.seg_y), (2, pg.seg_z)):
    d = p1[axis] - p0[axis]
    seg.append(Polynomial(degree=5, dt=dur, coeffs=[p0[axis], 0.0, 0.0, 10 * d, -15 * d, 6 * d]))
poly_client.send_goal(pg)
rospy.sleep(0.2)
r = poly()
check('poly_tracker transition', r.success, r.message or 'ok')
rospy.sleep(dur + 3.0)
err = math.dist(pos(), p1)
check('poly trajectory 0.8 m', err < 0.25, 'error %.2f m, bridge: %s' % (err, st['bridge']))

# 4. The FSM trigger.
r = start()
wait(lambda: st['path'] is not None, 3, 'waypoints')
check('start_exploration publishes trigger', r.success and st['path'] is not None and len(st['path'].poses) == 1,
      r.message)

set_mode(custom_mode='LAND')
wait(lambda: not st['state'].armed, 60, 'landed')
print('PASS' if all(results) else 'FAIL')
sys.exit(0 if all(results) else 1)
