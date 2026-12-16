#!/usr/bin/env python3
"""Turn the handheld-auto planner on when the vehicle arms, off when it disarms.

For setup/fcu_odom_mapping.launch (manual flight, planning only). The planner's
automatic mode (/exploration_node/handheld_enable) must not start before arming:
fcu_odom_as_vins.py publishes no pose until then, because the origin is the take-off
point. This node watches /mavros/state and calls the service on each armed/disarmed
edge, retrying every second until the planner accepts. Nothing is sent to the FC.

Params:
  ~service          default /exploration_node/handheld_enable
  ~pause_on_disarm  default true: pause planning on landing, resume on the next arming
  ~enable_at_start  default false: handheld test, turn the planner on at start and ignore
                    arming (fcu_odom_as_vins.py then publishes without arming too)
"""
import rospy
from mavros_msgs.msg import State
from std_srvs.srv import SetBool


class PlannerEnableOnArm(object):
    def __init__(self):
        self.service = rospy.get_param('~service', '/exploration_node/handheld_enable')
        self.pause_on_disarm = rospy.get_param('~pause_on_disarm', True)
        self.armed = None      # last armed state seen
        self.wanted = None     # True/False: state still to be sent to the planner
        if rospy.get_param('~enable_at_start', False):
            self.wanted = True
            rospy.loginfo('planner_enable_on_arm: handheld test, planner starts now (arming ignored)')
        else:
            rospy.Subscriber('/mavros/state', State, self.state_cb, queue_size=1)
            rospy.loginfo('planner_enable_on_arm: planner starts when the vehicle arms')
        rospy.Timer(rospy.Duration(1.0), self.tick)

    def state_cb(self, msg):
        if not msg.connected or msg.armed == self.armed:
            return
        first = self.armed is None
        self.armed = msg.armed
        if msg.armed:
            self.wanted = True
        elif self.pause_on_disarm and not first:
            self.wanted = False
        self.tick(None)

    def tick(self, _evt):
        if self.wanted is None:
            return
        want = self.wanted
        try:
            rospy.wait_for_service(self.service, timeout=0.5)
            resp = rospy.ServiceProxy(self.service, SetBool)(want)
        except (rospy.ROSException, rospy.ServiceException) as e:
            rospy.logwarn_throttle(5, 'planner_enable_on_arm: %s not ready (%s), retrying' % (self.service, e))
            return
        if not resp.success:
            rospy.logerr_throttle(10, 'planner_enable_on_arm: planner refused: %s' % resp.message)
            return
        if self.wanted == want:
            self.wanted = None
        rospy.loginfo('planner_enable_on_arm: %s -> %s' % ('armed' if want else 'disarmed', resp.message))


if __name__ == '__main__':
    rospy.init_node('planner_enable_on_arm')
    PlannerEnableOnArm()
    rospy.spin()
