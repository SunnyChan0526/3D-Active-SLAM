#!/usr/bin/env python3
"""Can GUIDED setpoints avoid the barometer's height drift? (2026-12-31)

ArduCopter SITL with a simulated baro drift (SIM_BARO_DRIFT, m/s: the baro reads higher and
higher, like the real drone on 2026-12-23). Each case sends a different kind of setpoint for
--case-s seconds while moving 5 m sideways, and compares the change of the EKF height (what
the FC thinks) with the GPS height (SITL's GPS is accurate, so it stands in for the truth):
  full      position x, y, z (what ardupilot_bridge sends now)
  vel_z0    velocity only: x/y from a P controller on the position error, vz = 0
  offset_z0 MAV_FRAME_LOCAL_OFFSET_NED: x/y offset to the target, z offset 0
  ignore_pz position with only the z-ignore bit set, z field 5 m below: is the bit honoured?
Usage (container, with SITL from start_sitl.sh on tcp 5760 and mavros running):
  baro_drift_test.py [--drift 0.05] [--case-s 60] [--alt 15]
"""
import argparse
import math

import rospy
from mavros_msgs.msg import ParamValue, PositionTarget, State
from mavros_msgs.srv import CommandBool, CommandTOL, ParamSet, SetMode, StreamRate
from nav_msgs.msg import Odometry
from sensor_msgs.msg import NavSatFix

T = PositionTarget
POS_ONLY = T.IGNORE_VX | T.IGNORE_VY | T.IGNORE_VZ | T.IGNORE_AFX | T.IGNORE_AFY | T.IGNORE_AFZ | T.IGNORE_YAW_RATE
VEL_ONLY = T.IGNORE_PX | T.IGNORE_PY | T.IGNORE_PZ | T.IGNORE_AFX | T.IGNORE_AFY | T.IGNORE_AFZ | T.IGNORE_YAW_RATE


class Test(object):
    def __init__(self):
        rospy.init_node('baro_drift_test')
        self.state, self.odom, self.fix = State(), None, None
        rospy.Subscriber('/mavros/state', State, lambda m: setattr(self, 'state', m))
        rospy.Subscriber('/mavros/local_position/odom', Odometry, lambda m: setattr(self, 'odom', m))
        rospy.Subscriber('/mavros/global_position/raw/fix', NavSatFix, lambda m: setattr(self, 'fix', m))
        self.pub = rospy.Publisher('/mavros/setpoint_raw/local', PositionTarget, queue_size=1)
        for s in ('/mavros/set_mode', '/mavros/cmd/arming', '/mavros/cmd/takeoff', '/mavros/param/set'):
            rospy.wait_for_service(s, timeout=120)
        self.mode = rospy.ServiceProxy('/mavros/set_mode', SetMode)
        self.arm = rospy.ServiceProxy('/mavros/cmd/arming', CommandBool)
        self.takeoff = rospy.ServiceProxy('/mavros/cmd/takeoff', CommandTOL)
        self.param = rospy.ServiceProxy('/mavros/param/set', ParamSet)
        rospy.ServiceProxy('/mavros/set_stream_rate', StreamRate)(stream_id=0, message_rate=20, on_off=True)

    def pos(self):
        p = self.odom.pose.pose.position
        return p.x, p.y, p.z

    def wait(self, cond, timeout, what):
        end = rospy.get_time() + timeout
        while not rospy.is_shutdown() and rospy.get_time() < end:
            if cond():
                return
            rospy.sleep(0.2)
        raise RuntimeError('timeout: ' + what)

    def set_param(self, name, value):
        r = self.param(param_id=name, value=ParamValue(real=value))
        print('  %s = %s (%s)' % (name, value, 'ok' if r.success else 'FAILED'))

    def fly_up(self, alt):
        self.wait(lambda: self.odom is not None and self.fix is not None, 60, 'odometry / GPS')
        self.wait(lambda: self.mode(custom_mode='GUIDED').mode_sent and self.state.mode == 'GUIDED', 30, 'GUIDED')
        self.wait(lambda: self.arm(True).success, 90, 'arming (EKF not ready?)')
        self.takeoff(altitude=alt)
        self.wait(lambda: self.pos()[2] > alt - 0.3, 60, 'take-off')
        rospy.sleep(3)

    def run_case(self, name, seconds, target):
        x0, y0, z0 = self.pos()
        g0 = self.fix.altitude
        tx, ty = target
        rate = rospy.Rate(20)
        end = rospy.get_time() + seconds
        while not rospy.is_shutdown() and rospy.get_time() < end:
            x, y, z = self.pos()
            m = T()
            m.header.stamp = rospy.Time.now()
            m.coordinate_frame = T.FRAME_LOCAL_NED
            if name == 'full':
                m.type_mask = POS_ONLY | T.IGNORE_YAW
                m.position.x, m.position.y, m.position.z = tx, ty, z0
            elif name == 'vel_z0':
                m.type_mask = VEL_ONLY | T.IGNORE_YAW
                ex, ey = tx - x, ty - y
                k = min(1.0, 0.5 / max(1e-6, 0.8 * math.hypot(ex, ey)))
                m.velocity.x, m.velocity.y, m.velocity.z = 0.8 * ex * k, 0.8 * ey * k, 0.0
            elif name == 'offset_z0':
                m.coordinate_frame = T.FRAME_LOCAL_OFFSET_NED
                m.type_mask = POS_ONLY | T.IGNORE_YAW
                m.position.x, m.position.y, m.position.z = tx - x, ty - y, 0.0
            elif name == 'ignore_pz':
                m.type_mask = POS_ONLY | T.IGNORE_PZ | T.IGNORE_YAW
                m.position.x, m.position.y, m.position.z = tx, ty, z0 - 5.0
            self.pub.publish(m)
            rate.sleep()
        x, y, z = self.pos()
        dz_ekf, dz_gps = z - z0, self.fix.altitude - g0
        print('%-10s %3.0f s  horizontal error %.2f m   EKF height %+.2f m   real (GPS) height %+.2f m'
              % (name, seconds, math.hypot(tx - x, ty - y), dz_ekf, dz_gps))
        return dz_gps


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--drift', type=float, default=0.05)
    ap.add_argument('--case-s', type=float, default=60.0)
    ap.add_argument('--alt', type=float, default=15.0)
    ap.add_argument('--cases', default='full,vel_z0,offset_z0,ignore_pz')
    a = ap.parse_args()
    t = Test()
    t.fly_up(a.alt)
    print('hovering at %.1f m; baro drift %.3f m/s from now (%.1f m per case)'
          % (t.pos()[2], a.drift, a.drift * a.case_s))
    t.set_param('SIM_BARO_DRIFT', a.drift)
    side = 5.0
    for i, name in enumerate(a.cases.split(',')):
        x, y, _ = t.pos()
        t.run_case(name, a.case_s if name != 'ignore_pz' else 20.0,
                   (x + (side if i % 2 == 0 else -side), y))
    t.set_param('SIM_BARO_DRIFT', 0.0)
    t.mode(custom_mode='LAND')
    print('landing')


if __name__ == '__main__':
    main()
