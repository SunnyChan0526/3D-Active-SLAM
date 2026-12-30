#!/usr/bin/env python3
"""Bridge the KR planner/trackers to ArduPilot GUIDED mode through MAVROS.

  ~odom (nav_msgs/Odometry, VINS)      -> mavros/vision_pose/pose  (EKF3 external nav)
  ~position_cmd (kr_mav_msgs/PositionCommand from trackers_manager)
                                       -> mavros/setpoint_raw/local (pos [+vel] [+acc] + yaw)

It never arms, takes off or changes flight mode: the pilot does that on the RC.
Setpoints are only forwarded while the command and the vision pose are fresh,
the target is inside the geofence and close to the vehicle. Otherwise new targets are
not forwarded; losing vision is handled by ArduPilot's EKF failsafe.

Stop on refusal: ArduPilot does NOT simply hold after the last setpoint. With a velocity in
it, GUIDED keeps moving the position target along that velocity until GUID_TIMEOUT (3 s): in
SITL on 2026-12-29 a geofence refusal at 0.4 m/s still carried the vehicle 1.7 m past the fence.
So when forwarding stops in GUIDED, the bridge sends the last target it sent with zero velocity
and acceleration for ~hold_time (1 s), then nothing. The hold target is forgotten when the mode
leaves GUIDED, so going back to GUIDED never flies the vehicle back to an old point.

Setpoints are sent only in GUIDED (~required_mode, '' = any mode): ArduPilot ignores them
in other modes anyway, but this way the bridge also goes quiet the moment the pilot takes over.

~frame:
  vision      (default) VINS feeds EKF3, so the planner's world is the FC's local frame.
  fcu_origin  GPS mode (setup/fcu_odom_autonomous.launch): the planner works in the
              VINS-like world of fcu_odom_as_vins.py (origin at take-off, rotated), the EKF
              uses GPS. Setpoints are converted back with fcu_odom_as_vins' ~origin topic
              (~origin_topic) and ~camera_offset; nothing is sent before the origin arrives.
              forward_vision is forced off (feeding the FC its own pose back would be a loop).
"""
import math
import re

import rospy
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import PositionTarget, State
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from kr_mav_msgs.msg import PositionCommand

from kr_ardupilot_bridge.logic import Limits, decide, type_mask, vins_to_fcu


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
        self.required_mode = gp('~required_mode', 'GUIDED')
        self.frame = gp('~frame', 'vision')
        self.camera_offset = tuple(gp('~camera_offset', [0.0, 0.0, 0.0]))
        self.origin = None   # (position, yaw) of the planner world in the FC frame
        self.hold_time = gp('~hold_time', 1.0)
        self.last_sent = None      # last forwarded target, FC frame
        self.blocked_since = None
        if self.frame not in ('vision', 'fcu_origin'):
            raise rospy.ROSInitException('~frame must be vision or fcu_origin, not %r' % self.frame)
        if self.frame == 'fcu_origin' and self.forward_vision:
            rospy.logwarn('[ardupilot_bridge] frame fcu_origin: forward_vision forced off')
            self.forward_vision = False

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
        if self.frame == 'fcu_origin':
            rospy.Subscriber(gp('~origin_topic', '/fcu_odom_as_vins/origin'), PoseStamped,
                             self.origin_cb, queue_size=1)
        rospy.Timer(rospy.Duration(1.0 / self.rate_hz), self.tick)
        rospy.loginfo('[ardupilot_bridge] geofence %s..%s, max_speed %.2f, max_jump %.2f, velocity %s, accel %s, '
                      'frame %s, mode %s', self.limits.box_min, self.limits.box_max, self.limits.max_speed,
                      self.limits.max_jump, self.use_velocity, self.use_accel, self.frame,
                      self.required_mode or 'any')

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

    def origin_cb(self, msg):
        p, q = msg.pose.position, msg.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.origin = ((p.x, p.y, p.z), yaw)
        rospy.loginfo('[ardupilot_bridge] planner world origin in FC frame (%.2f %.2f %.2f), yaw %.1f deg',
                      p.x, p.y, p.z, math.degrees(yaw))

    def tick(self, _event):
        target, reason = decide(rospy.get_time(), self.cmd, self.cmd_stamp,
                                self.vehicle_pos, self.vision_stamp, self.limits,
                                mode=self.mode, required_mode=self.required_mode)
        if target is not None and self.frame == 'fcu_origin':
            if self.origin is None:
                target, reason = None, 'no fcu_odom_as_vins origin yet'
            else:
                target = vins_to_fcu(target, self.origin[0], self.origin[1], self.camera_offset)
        # Compare without the numbers, so "position_cmd stale (0.25 s)" is logged once, not every tick.
        reason_key = re.sub(r'-?[\d.]+', '#', reason)
        if reason_key != self.last_reason:
            self.last_reason = reason_key
            text = '%s (mode %s)' % (reason, self.mode or '?')
            self.status_pub.publish(String(data=text))
            (rospy.loginfo if target else rospy.logwarn)('[ardupilot_bridge] %s', text)
        now = rospy.get_time()
        if target is not None:
            self.last_sent = target
            self.blocked_since = None
        else:
            if self.required_mode and self.mode != self.required_mode:
                self.last_sent = None           # pilot has control: forget the hold target
                return
            if self.last_sent is None:
                return
            if self.blocked_since is None:
                self.blocked_since = now
                rospy.logwarn('[ardupilot_bridge] stopping: holding the last target for %.1f s', self.hold_time)
            if now - self.blocked_since > self.hold_time:
                return
            target = dict(self.last_sent, vel=(0.0, 0.0, 0.0), acc=(0.0, 0.0, 0.0))
        self.publish(target)

    def publish(self, target):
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
