#!/usr/bin/env python3
"""SITL test of VINS -> EKF3 external nav with no GPS (simulation only).

Expects SITL started with test/sitl/extnav.parm and test/sitl/extnav_sitl.launch
(fake VINS in the camera IMU optical frame with latency, noise and a yaw offset,
vins_body_odom converting it to /vins_estimator/odometry_body, the bridge forwarding
that as vision, trackers_manager and tracker_services on the body-frame topic).

Checks:
  1. EKF3 converges to the vision pose on the ground (position and yaw, in the
     rotated VINS frame) after the EKF origin is set
  2. takeoff and hover in GUIDED on vision only
  3. a LineTracker goal in the VINS frame is reached, and EKF stays on vision in flight
  4. losing VINS: the bridge stops and ArduPilot's EKF failsafe switches to LAND
The test plays the pilot: GUIDED, arm, take off.
"""
import math
import sys
import actionlib
import rospy
from geographic_msgs.msg import GeoPointStamped
from kr_tracker_msgs.msg import LineTrackerAction, LineTrackerGoal
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, CommandHome, CommandTOL, SetMode, StreamRate
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger

rospy.init_node('sitl_extnav_test')
st = {'state': State(), 'ekf': None, 'vins': None, 'raw': None, 'bridge': ''}
rospy.Subscriber('/mavros/state', State, lambda m: st.__setitem__('state', m))
rospy.Subscriber('/mavros/local_position/odom', Odometry, lambda m: st.__setitem__('ekf', m))
rospy.Subscriber('/vins_estimator/odometry_body', Odometry, lambda m: st.__setitem__('vins', m))
rospy.Subscriber('/vins_estimator/odometry', Odometry, lambda m: st.__setitem__('raw', m))
rospy.Subscriber('/ardupilot_bridge/status', String, lambda m: st.__setitem__('bridge', m.data))
results = []


def pos(key):
    p = st[key].pose.pose.position
    return (p.x, p.y, p.z)


def yaw(key):
    q = st[key].pose.pose.orientation
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def ekf_err():
    dy = (yaw('ekf') - yaw('vins') + math.pi) % (2 * math.pi) - math.pi
    return math.dist(pos('ekf'), pos('vins')), abs(dy)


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
            '/quadrotor/tracker_services/hover', '/fake_vins/pause'):
    rospy.wait_for_service(srv, timeout=90)
wait(lambda: st['state'].connected, 60, 'FCU')
rospy.ServiceProxy('/mavros/set_stream_rate', StreamRate)(stream_id=0, message_rate=20, on_off=True)
if not wait(lambda: st['vins'] is not None and st['raw'] is not None, 30, 'fake VINS'):
    sys.exit(2)


def roll(key):
    q = st[key].pose.pose.orientation
    return math.atan2(2.0 * (q.w * q.x + q.y * q.z), 1.0 - 2.0 * (q.x * q.x + q.y * q.y))


# Raw VINS is in the camera IMU optical frame (roll ~ -90 deg on the ground); the flight
# path must use the converted body frame (roll ~ 0).
check('VINS optical -> body conversion', abs(roll('raw') + math.pi / 2) < 0.1 and abs(roll('vins')) < 0.1,
      'roll raw %.1f deg, body %.1f deg' % (math.degrees(roll('raw')), math.degrees(roll('vins'))))

# No GPS: the EKF needs an origin before it can output a local position.
origin_pub = rospy.Publisher('/mavros/global_position/set_gp_origin', GeoPointStamped, queue_size=1)
origin = GeoPointStamped()
origin.position.latitude, origin.position.longitude, origin.position.altitude = -35.363261, 149.165230, 584.0


gp_origin = []
rospy.Subscriber('/mavros/global_position/gp_origin', GeoPointStamped, lambda m: gp_origin.append(m))


def send_origin():
    origin.header.stamp = rospy.Time.now()
    origin_pub.publish(origin)
    return bool(gp_origin)


ok = wait(send_origin, 30, 'GPS_GLOBAL_ORIGIN')
check('EKF origin set', ok, 'gp_origin received' if ok else 'no GPS_GLOBAL_ORIGIN from FCU')


def converged():
    if st['ekf'] is None:
        return False
    d, dy = ekf_err()
    return d < 0.15 and dy < 0.1


t0 = rospy.get_time()
ok = wait(converged, 120, 'EKF on vision')
d, dy = ekf_err() if st['ekf'] is not None else (float('nan'), float('nan'))
check('EKF converges to vision (ground)', ok,
      'after %.0f s: pos err %.2f m, yaw err %.3f rad (VINS yaw %.2f)' % (rospy.get_time() - t0, d, dy,
                                                                         yaw('vins') if st['vins'] else 0))
if not ok:
    sys.exit(1)

# No GPS: home is not set automatically either, and arming waits for it. Set it to the
# current EKF position. Do not pass the origin coordinates: MAVROS converts the origin
# altitude to ellipsoid height but not home's, so home would end up ~20 m off in z and
# a 1 m takeoff would climb to ~21 m.
rospy.wait_for_service('/mavros/cmd/set_home', timeout=10)
home = rospy.ServiceProxy('/mavros/cmd/set_home', CommandHome)(current_gps=True, latitude=0, longitude=0,
                                                               altitude=0)
check('set home (current position)', home.success, 'result %d' % home.result)

set_mode = rospy.ServiceProxy('/mavros/set_mode', SetMode)
arm = rospy.ServiceProxy('/mavros/cmd/arming', CommandBool)
armed = False
end = rospy.get_time() + 180
while rospy.get_time() < end and not armed:
    set_mode(custom_mode='GUIDED')
    rospy.sleep(1.0)
    if st['state'].mode == 'GUIDED' and arm(True).success:
        armed = wait(lambda: st['state'].armed, 5, 'armed')
    else:
        rospy.sleep(3.0)
check('arm in GUIDED without GPS', armed, 'mode %s' % st['state'].mode)
if not armed:
    sys.exit(1)
rospy.ServiceProxy('/mavros/cmd/takeoff', CommandTOL)(altitude=1.0, latitude=0, longitude=0, min_pitch=0, yaw=0)
ok = wait(lambda: pos('vins')[2] > 0.9, 30, 'takeoff')
rospy.sleep(2.0)
check('takeoff on vision', ok, 'VINS z %.2f, EKF z %.2f' % (pos('vins')[2], pos('ekf')[2]))

# Hover via trackers + bridge, judged on the (fake) VINS pose, i.e. ground truth.
before = pos('vins')
r = rospy.ServiceProxy('/quadrotor/tracker_services/hover', Trigger)()
worst = [0.0, 0.0]


def track():
    d, dy = ekf_err()
    worst[0], worst[1] = max(worst[0], d), max(worst[1], dy)
    return False


end = rospy.get_time() + 5
while rospy.get_time() < end:
    track()
    rospy.sleep(0.1)
drift = math.dist(pos('vins'), before)
check('hover on vision', r.success and drift < 0.3 and st['bridge'].startswith('ok'),
      'drift %.2f m, bridge: %s' % (drift, st['bridge']))

# LineTracker goal 0.8 m along VINS x (0.6 rad off east), as msPlannerManager::goTo.
client = actionlib.SimpleActionClient('/quadrotor/trackers_manager/line_tracker_min_jerk/LineTracker',
                                      LineTrackerAction)
client.wait_for_server(rospy.Duration(5))
p0 = pos('vins')
goal = LineTrackerGoal(x=p0[0] + 0.8, y=p0[1], z=1.2, yaw=yaw('vins'), v_des=0.4, a_des=0.5, relative=False)
client.send_goal(goal)
end = rospy.get_time() + 12
while rospy.get_time() < end:
    track()
    rospy.sleep(0.1)
err = math.dist(pos('vins'), (goal.x, goal.y, goal.z))
check('line goal 0.8 m in VINS frame', err < 0.25, 'error %.2f m, bridge: %s' % (err, st['bridge']))
check('EKF stays on vision in flight', worst[0] < 0.2 and worst[1] < 0.1,
      'max pos err %.2f m, max yaw err %.3f rad' % tuple(worst))

# VINS loss: bridge stops forwarding, EKF failsafe should switch to LAND.
was_ok = st['bridge'].startswith('ok')
rospy.ServiceProxy('/fake_vins/pause', SetBool)(True)
t0 = rospy.get_time()
# trackers_manager runs on VINS too, so its commands usually go stale first.
stopped = wait(lambda: not st['bridge'].startswith('ok'), 2, 'bridge stop')
check('bridge stops on VINS loss', was_ok and stopped,
      'after %.2f s, bridge: %s' % (rospy.get_time() - t0, st['bridge']))
landing = wait(lambda: st['state'].mode == 'LAND', 30, 'EKF failsafe LAND')
check('EKF failsafe -> LAND', landing, 'mode %s after %.1f s' % (st['state'].mode, rospy.get_time() - t0))
if not landing:
    set_mode(custom_mode='LAND')
wait(lambda: not st['state'].armed, 90, 'disarm')
print('PASS' if all(results) else 'FAIL')
sys.exit(0 if all(results) else 1)
