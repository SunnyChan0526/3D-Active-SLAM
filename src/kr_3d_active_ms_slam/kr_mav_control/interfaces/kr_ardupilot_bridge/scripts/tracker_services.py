#!/usr/bin/env python3
"""Tracker services for ArduPilot flights, replacing kr_mav_manager/mav_services.

mav_services runs its own motors/takeoff state machine for the SO3 stack and
refuses goTo/hover unless it armed the vehicle itself. With ArduPilot the pilot
arms and takes off, so this node only drives trackers_manager:

  ~hover            (std_srvs/Trigger) hold the current VINS position and yaw
                    with LineTrackerMinJerk. Call after switching to GUIDED.
  ~poly_tracker     (std_srvs/Trigger) switch to PolyTracker. This is the
                    planner's srv_name, called after each trajectory is sent.
  ~start_exploration (std_srvs/Trigger) publish the waypoint that moves the
                    exploration FSM from WAIT_TRIGGER to planning.
"""
import math
import actionlib
import rospy
from geometry_msgs.msg import PoseStamped
from kr_tracker_msgs.msg import LineTrackerAction, LineTrackerGoal
from kr_tracker_msgs.srv import Transition
from nav_msgs.msg import Odometry, Path
from std_srvs.srv import Trigger, TriggerResponse

LINE_TRACKER = 'kr_trackers/LineTrackerMinJerk'
POLY_TRACKER = 'kr_trackers/PolyTracker'


class TrackerServices(object):
    def __init__(self):
        self.odom = None
        self.odom_time = None
        self.max_odom_age = rospy.get_param('~max_odom_age', 0.3)
        self.trackers_ns = rospy.get_param('~trackers_manager', 'trackers_manager')
        self.transition_srv = rospy.ServiceProxy(self.trackers_ns + '/transition', Transition)
        self.line_client = actionlib.SimpleActionClient(
            self.trackers_ns + '/line_tracker_min_jerk/LineTracker', LineTrackerAction)
        self.waypoint_pub = rospy.Publisher('~waypoints', Path, queue_size=1, latch=False)
        rospy.Subscriber('~odom', Odometry, self.odom_cb, queue_size=1)
        rospy.Service('~hover', Trigger, self.hover)
        rospy.Service('~poly_tracker', Trigger, self.poly_tracker)
        rospy.Service('~start_exploration', Trigger, self.start_exploration)

    def odom_cb(self, msg):
        self.odom = msg
        self.odom_time = rospy.get_time()

    def fresh_odom(self):
        return self.odom is not None and rospy.get_time() - self.odom_time < self.max_odom_age

    def transition(self, tracker):
        try:
            rospy.wait_for_service(self.trackers_ns + '/transition', timeout=1.0)
            res = self.transition_srv(tracker=tracker)
            return res.success, res.message
        except (rospy.ROSException, rospy.ServiceException) as e:
            return False, str(e)

    def hover(self, _req):
        if not self.fresh_odom():
            return TriggerResponse(False, 'no fresh odometry')
        if not self.line_client.wait_for_server(rospy.Duration(1.0)):
            return TriggerResponse(False, 'LineTrackerMinJerk action server not available')
        p = self.odom.pose.pose.position
        q = self.odom.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        goal = LineTrackerGoal(x=p.x, y=p.y, z=p.z, yaw=yaw, v_des=0.3, a_des=0.5, relative=False)
        self.line_client.send_goal(goal)
        ok, msg = self.transition(LINE_TRACKER)
        text = 'hold (%.2f, %.2f, %.2f) yaw %.2f: %s' % (p.x, p.y, p.z, yaw, msg or ok)
        rospy.loginfo('[tracker_services] %s', text)
        return TriggerResponse(ok, text)

    def poly_tracker(self, _req):
        ok, msg = self.transition(POLY_TRACKER)
        return TriggerResponse(ok, msg)

    def start_exploration(self, _req):
        if not self.fresh_odom():
            return TriggerResponse(False, 'no fresh odometry')
        path = Path()
        path.header.stamp = rospy.Time.now()
        path.header.frame_id = 'world'
        pose = PoseStamped()
        pose.header = path.header
        pose.pose = self.odom.pose.pose
        path.poses.append(pose)
        self.waypoint_pub.publish(path)
        return TriggerResponse(True, 'exploration trigger sent')


if __name__ == '__main__':
    rospy.init_node('tracker_services')
    TrackerServices()
    rospy.spin()
