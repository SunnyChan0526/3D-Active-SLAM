#!/usr/bin/env python3
"""Bridge the KR planner/trackers to ArduPilot GUIDED mode through MAVROS.

  ~odom (nav_msgs/Odometry, VINS)      -> mavros/vision_pose/pose  (EKF3 external nav)
  ~position_cmd (kr_mav_msgs/PositionCommand from trackers_manager)
                                       -> mavros/setpoint_raw/local (pos [+vel] [+acc] + yaw)

It never arms, takes off or changes flight mode: the pilot does that on the RC.
Setpoints are only forwarded while the command and the vision pose are fresh,
the target is inside the geofence and close to the vehicle. Otherwise nothing is
sent and ArduPilot keeps its last target (GUIDED holds position); losing vision
is handled by ArduPilot's EKF failsafe.
"""
import rospy
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import PositionTarget, State
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from kr_mav_msgs.msg import PositionCommand

from kr_ardupilot_bridge.logic import Limits, decide, type_mask


class ArduPilotBridge(object):
    def __init__(self):
        gp = rospy.get_param
        self.limits = Limits(
            box_min=gp('~geofence_min', [-3.0, -3.0, 0.0]),
            box_max=gp('~geofence_max', [3.0, 3.0, 1.5]),
            max_speed=gp('~max_speed', 0.5),
            max_accel=gp('~max_accel', 1.0),
            max_jump=gp('~max_jump', 1.0),
            cmd_timeout=gp('~cmd_timeout', 0.2),
            vision_timeout=gp('~vision_timeout', 0.3))
        self.use_velocity = gp('~use_velocity', True)
        self.use_accel = gp('~use_accel', False)
        self.forward_vision = gp('~forward_vision', True)
        self.rate_hz = gp('~rate', 20.0)

        self.cmd = None
        self.cmd_stamp = None
        self.vehicle_pos = None
        self.vision_stamp = None
        self.mode = ''
        self.last_reason = None

        self.vision_pub = rospy.Publisher('mavros/vision_pose/pose', PoseStamped, queue_size=10)
        self.sp_pub = rospy.Publisher('mavros/setpoint_raw/local', PositionTarget, queue_size=10)
        self.status_pub = rospy.Publisher('~status', String, queue_size=10, latch=True)
        rospy.Subscriber('~odom', Odometry, self.odom_cb, queue_size=10, tcp_nodelay=True)
        rospy.Subscriber('~position_cmd', PositionCommand, self.cmd_cb, queue_size=10, tcp_nodelay=True)
        rospy.Subscriber('mavros/state', State, self.state_cb, queue_size=10)
        rospy.Timer(rospy.Duration(1.0 / self.rate_hz), self.tick)
        rospy.loginfo('[ardupilot_bridge] geofence %s..%s, max_speed %.2f, max_jump %.2f, velocity %s, accel %s',
                      self.limits.box_min, self.limits.box_max, self.limits.max_speed,
                      self.limits.max_jump, self.use_velocity, self.use_accel)

    def odom_cb(self, msg):
        # Freshness uses arrival time: VINS stamps are image times, so receive time
        # also captures VINS processing latency.
        self.vision_stamp = rospy.get_time()
        p = msg.pose.pose.position
        self.vehicle_pos = (p.x, p.y, p.z)
        if self.forward_vision:
            out = PoseStamped()
            out.header = msg.header
            out.pose = msg.pose.pose
            self.vision_pub.publish(out)

    def cmd_cb(self, msg):
        self.cmd_stamp = rospy.get_time()
        self.cmd = {
            'pos': (msg.position.x, msg.position.y, msg.position.z),
            'vel': (msg.velocity.x, msg.velocity.y, msg.velocity.z),
            'acc': (msg.acceleration.x, msg.acceleration.y, msg.acceleration.z),
            'yaw': msg.yaw,
        }

    def state_cb(self, msg):
        self.mode = msg.mode

    def tick(self, _event):
        target, reason = decide(rospy.get_time(), self.cmd, self.cmd_stamp,
                                self.vehicle_pos, self.vision_stamp, self.limits)
        if reason != self.last_reason:
            self.last_reason = reason
            text = '%s (mode %s)' % (reason, self.mode or '?')
            self.status_pub.publish(String(data=text))
            (rospy.loginfo if target else rospy.logwarn)('[ardupilot_bridge] %s', text)
        if target is None:
            return
        sp = PositionTarget()
        sp.header.stamp = rospy.Time.now()
        sp.header.frame_id = 'map'
        sp.coordinate_frame = PositionTarget.FRAME_LOCAL_NED  # mavros converts ENU -> NED
        sp.type_mask = type_mask(self.use_velocity, self.use_accel)
        sp.position.x, sp.position.y, sp.position.z = target['pos']
        sp.velocity.x, sp.velocity.y, sp.velocity.z = target['vel']
        sp.acceleration_or_force.x, sp.acceleration_or_force.y, sp.acceleration_or_force.z = target['acc']
        sp.yaw = target['yaw']
        self.sp_pub.publish(sp)


if __name__ == '__main__':
    rospy.init_node('ardupilot_bridge')
    ArduPilotBridge()
    rospy.spin()
