"""Shared helpers for the stage 2a SITL tests (setup/sitl_gps). The tests play the pilot:
they arm, take off and switch modes through MAVROS, which on the real drone the pilot does
on the RC."""
import math
import os
import sys

import rospy
import yaml
from mavros_msgs.msg import OverrideRCIn, PositionTarget, State
from mavros_msgs.srv import CommandBool, CommandTOL, SetMode, StreamRate
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Log
from std_msgs.msg import String
from std_srvs.srv import Trigger
from kr_mav_msgs.msg import PositionCommand

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', '..', 'src', 'kr_3d_active_ms_slam', 'kr_mav_control',
                                'interfaces', 'kr_ardupilot_bridge', 'src'))
from kr_ardupilot_bridge.logic import vins_to_fcu  # noqa: E402

NS = '/quadrotor'


class Rig(object):
    def __init__(self, name):
        rospy.init_node(name)
        self.state = State()
        self.fcu = None            # /mavros/local_position/odom (FC ENU)
        self.vins = None           # /vins_estimator/odometry_body (planner world, body)
        self.bridge = ''
        self.bridge_log = []       # (time, status)
        self.cmd = None
        self.setpoints = []        # (time, PositionTarget)
        self.fsm = []              # (time, text) from exploration_node
        self.origin = None
        rospy.Subscriber('/mavros/state', State, self._set('state'))
        rospy.Subscriber('/mavros/local_position/odom', Odometry, self._set('fcu'))
        rospy.Subscriber('/vins_estimator/odometry_body', Odometry, self._set('vins'))
        rospy.Subscriber('/ardupilot_bridge/status', String, self._bridge_cb)
        rospy.Subscriber(NS + '/position_cmd', PositionCommand, self._set('cmd'))
        rospy.Subscriber('/mavros/setpoint_raw/local', PositionTarget,
                         lambda m: self.setpoints.append((rospy.get_time(), m)))
        rospy.Subscriber('/rosout_agg', Log, self._log_cb)
        from geometry_msgs.msg import PoseStamped
        rospy.Subscriber('/fcu_odom_as_vins/origin', PoseStamped, self._set('origin'))
        self.rc_pub = rospy.Publisher('/mavros/rc/override', OverrideRCIn, queue_size=1)
        self.results = []
        self._rc_timer = None
        for srv in ('/mavros/set_mode', '/mavros/cmd/arming', '/mavros/cmd/takeoff',
                    '/mavros/set_stream_rate', NS + '/tracker_services/hover',
                    NS + '/tracker_services/start_exploration'):
            rospy.wait_for_service(srv, timeout=120)
        self.set_mode_srv = rospy.ServiceProxy('/mavros/set_mode', SetMode)
        self.arm_srv = rospy.ServiceProxy('/mavros/cmd/arming', CommandBool)
        self.takeoff_srv = rospy.ServiceProxy('/mavros/cmd/takeoff', CommandTOL)
        self.hover_srv = rospy.ServiceProxy(NS + '/tracker_services/hover', Trigger)
        self.explore_srv = rospy.ServiceProxy(NS + '/tracker_services/start_exploration', Trigger)
        rospy.ServiceProxy('/mavros/set_stream_rate', StreamRate)(stream_id=0, message_rate=30, on_off=True)
        world = yaml.safe_load(open(os.path.join(HERE, 'world.yaml')))['boxes']
        self.obstacles = {k: v for k, v in world.items() if k not in ('floor', 'ceiling')}

    def _set(self, key):
        return lambda m: setattr(self, key, m)

    def _bridge_cb(self, m):
        self.bridge = m.data
        self.bridge_log.append((rospy.get_time(), m.data))
        print('    [bridge] %s' % m.data)

    def _log_cb(self, m):
        if m.name == '/exploration_node' and '[FSM]: state:' in m.msg:
            self.fsm.append((rospy.get_time(), m.msg))

    # ---- pilot actions ----
    def set_mode(self, mode, timeout=10.0):
        end = rospy.get_time() + timeout
        while rospy.get_time() < end and not rospy.is_shutdown():
            if self.state.mode == mode:
                return True
            self.set_mode_srv(custom_mode=mode)
            rospy.sleep(0.5)
        return False

    def rc_sticks_centred(self, on):
        """Stand-in for the pilot's sticks, centred, in LOITER (SITL has no transmitter).
        Needs SYSID_MYGCS = MAVROS' system id (sitl_gps.parm). Re-sent at 5 Hz while on, since
        ArduPilot drops an override after RC_OVERRIDE_TIME."""
        if on and self._rc_timer is None:
            m = OverrideRCIn()
            m.channels = [1500, 1500, 1500, 1500] + [0] * 14
            self._rc_timer = rospy.Timer(rospy.Duration(0.2), lambda _e: self.rc_pub.publish(m))
        elif not on and self._rc_timer is not None:
            self._rc_timer.shutdown()
            self._rc_timer = None
            rospy.sleep(0.3)
            self.rc_pub.publish(OverrideRCIn(channels=[0] * 18))

    def arm_and_takeoff(self, height=1.5):
        print('pilot: GUIDED, arm, take off to %.1f m' % height)
        if not self.wait(lambda: self.fcu is not None, 120, 'FC odometry (GPS fix)'):
            return False
        end = rospy.get_time() + 120
        while rospy.get_time() < end and not rospy.is_shutdown():
            self.set_mode('GUIDED', 5)
            if self.state.mode == 'GUIDED' and self.arm_srv(True).success:
                break
            rospy.sleep(2.0)
        if not self.wait(lambda: self.state.armed, 10, 'armed'):
            return False
        rospy.sleep(1.0)
        self.takeoff_srv(altitude=height)
        return self.wait(lambda: self.fcu.pose.pose.position.z > height - 0.15, 40, 'take-off height')

    def land(self):
        print('pilot: LAND')
        self.set_mode('LAND')
        self.wait(lambda: not self.state.armed, 60, 'disarm after landing')

    # ---- helpers ----
    def wait(self, cond, timeout, what):
        end = rospy.get_time() + timeout
        while not rospy.is_shutdown() and rospy.get_time() < end:
            try:
                if cond():
                    return True
            except (AttributeError, TypeError):
                pass
            rospy.sleep(0.1)
        print('    TIMEOUT waiting for ' + what)
        return False

    def check(self, name, ok, detail=''):
        self.results.append((name, ok, detail))
        print('%-44s %s  %s' % (name, 'PASS' if ok else 'FAIL', detail))
        return ok

    def vins_pos(self):
        p = self.vins.pose.pose.position
        return (p.x, p.y, p.z)

    def fcu_pos(self):
        p = self.fcu.pose.pose.position
        return (p.x, p.y, p.z)

    def origin_tuple(self):
        p, q = self.origin.pose.position, self.origin.pose.orientation
        return (p.x, p.y, p.z), math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    def setpoints_since(self, t):
        return [m for (s, m) in self.setpoints if s >= t]

    def clearance(self, p, radius=0.0):
        """Distance from p to the nearest obstacle box (0 inside)."""
        best = float('inf')
        for b in self.obstacles.values():
            d = math.sqrt(sum(max(b[i] - p[i], 0.0, p[i] - b[i + 3]) ** 2 for i in range(3)))
            best = min(best, d)
        return best - radius

    def hold_drift(self, seconds):
        """Max horizontal / vertical displacement of the FC pose over `seconds`."""
        p0 = self.fcu_pos()
        dxy = dz = 0.0
        end = rospy.get_time() + seconds
        while rospy.get_time() < end and not rospy.is_shutdown():
            p = self.fcu_pos()
            dxy = max(dxy, math.hypot(p[0] - p0[0], p[1] - p0[1]))
            dz = max(dz, abs(p[2] - p0[2]))
            rospy.sleep(0.1)
        return dxy, dz

    def summary(self):
        failed = [r for r in self.results if not r[1]]
        print('\n%d/%d checks passed' % (len(self.results) - len(failed), len(self.results)))
        for name, _, detail in failed:
            print('  FAIL %s  %s' % (name, detail))
        return 0 if not failed else 1


def dist(a, b):
    return math.sqrt(sum((x - y) ** 2 for x, y in zip(a, b)))


__all__ = ['Rig', 'dist', 'vins_to_fcu', 'NS']
