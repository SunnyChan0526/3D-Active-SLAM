#!/usr/bin/env python3
"""Stand in for VINS with the flight controller's own EKF odometry (GPS/compass).

Lets the Active SLAM stack (SLAM, semantics, point clouds, planner) run on the drone
with VINS switched off. Everything downstream is written for VINS output, so this
node reproduces VINS' conventions exactly:
  - topics /vins_estimator/odometry and /vins_estimator/imu_propagate (via remaps)
  - header.frame_id 'world', child_frame_id 'world' (as VINS-Fusion publishes)
  - orientation of the camera IMU optical frame (x right, y down, z forward)
  - world frame: gravity aligned, origin at the take-off pose (first arming; nothing
    is published before that, ~origin_on_arm), yaw such that the
    camera's right axis (optical x) points along world +x at start, as VINS-Fusion
    initialises (so the camera initially looks along +y)
  - twist.linear in the world frame (MAVROS gives it in the body frame)

Output ~origin (geometry_msgs/PoseStamped, latched, frame 'fcu_local'): where this world
sits in the FC's local ENU frame, position = camera position at the origin, yaw = heading of
world +x. ardupilot_bridge (frame:=fcu_origin) uses it to send GUIDED setpoints back in the
FC's frame in GPS autonomous flight (setup/fcu_odom_autonomous.launch).

Input: ~input = /mavros/local_position/odom (ENU, body FLU). Needs an EKF position,
i.e. GPS lock outdoors. Accuracy is the FC's (GPS ~1 m), so maps will be coarser
than with VINS; this is for running the stack, not for map quality.

Params:
  ~camera_mount_rpy  camera relative to the body, rad (e.g. [0, 0.26, 0] = 15 deg down)
  ~camera_offset     camera position in the body frame FLU, m
  ~stream_rate       Hz requested from the FC via /mavros/set_stream_rate (0 = don't)
"""
import math
import rospy
from mavros_msgs.msg import State
from mavros_msgs.srv import StreamRate
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from kr_ardupilot_bridge import frames


def rot_z(a):
    c, s = math.cos(a), math.sin(a)
    return ((c, -s, 0.0), (s, c, 0.0), (0.0, 0.0, 1.0))


class FcuOdomAsVins(object):
    def __init__(self):
        mount = tuple(rospy.get_param('~camera_mount_rpy', [0.0, 0.0, 0.0]))
        self.offset = tuple(rospy.get_param('~camera_offset', [0.0, 0.0, 0.0]))
        self.flu_to_opt = frames.transpose(frames.sensor_from_flu('optical', mount))
        self.origin = None   # (p0 camera position ENU, R_vins_enu)
        self.pub_odom = rospy.Publisher('~odometry', Odometry, queue_size=10, tcp_nodelay=True)
        self.pub_prop = rospy.Publisher('~imu_propagate', Odometry, queue_size=10, tcp_nodelay=True)
        self.pub_origin = rospy.Publisher('~origin', PoseStamped, queue_size=1, latch=True)
        # Origin at take-off: publish nothing until the vehicle is first armed, then latch
        # the origin on the next pose (kept across disarm/re-arm). The planner's map box is
        # relative to the origin, and the FC's EKF can jump tens of metres after power-up;
        # a flight on 2026-12-09 had its origin ~35 m from the take-off point.
        self.origin_on_arm = rospy.get_param('~origin_on_arm', True)
        self.armed_once = not self.origin_on_arm
        if self.origin_on_arm:
            rospy.Subscriber('/mavros/state', State, self.state_cb, queue_size=1)
            rospy.loginfo('fcu_odom_as_vins: waiting for the first arming to set the origin')
        rospy.Subscriber('~input', Odometry, self.cb, queue_size=10, tcp_nodelay=True)
        rate = rospy.get_param('~stream_rate', 30)
        if rate > 0:
            self.rate = rate
            self.timer = rospy.Timer(rospy.Duration(2.0), self.request_rate)
        self.last_warn = 0.0

    def request_rate(self, _evt):
        try:
            rospy.wait_for_service('/mavros/set_stream_rate', timeout=1.0)
            rospy.ServiceProxy('/mavros/set_stream_rate', StreamRate)(stream_id=0, message_rate=self.rate,
                                                                    on_off=True)
            if self.origin is not None:
                self.timer.shutdown()
        except (rospy.ROSException, rospy.ServiceException):
            pass

    def state_cb(self, msg):
        if msg.armed and not self.armed_once:
            self.armed_once = True
            rospy.loginfo('fcu_odom_as_vins: armed, origin = next pose')

    def cb(self, msg):
        if not self.armed_once:
            return
        o = msg.pose.pose.orientation
        r_flu = frames.quat_to_matrix(o.x, o.y, o.z, o.w)          # body FLU -> ENU
        p = msg.pose.pose.position
        off = frames.rotate_vec(r_flu, self.offset)
        p_cam = (p.x + off[0], p.y + off[1], p.z + off[2])
        r_opt = frames.matmul(r_flu, self.flu_to_opt)               # optical -> ENU
        if self.origin is None:
            yaw0 = math.atan2(r_opt[1][0], r_opt[0][0])             # heading of optical x
            self.origin = (p_cam, rot_z(-yaw0))
            rospy.loginfo('fcu_odom_as_vins: origin ENU (%.2f %.2f %.2f), camera right axis heading %.1f deg'
                          % (p_cam + (math.degrees(yaw0),)))
            o_msg = PoseStamped()
            o_msg.header.stamp = msg.header.stamp
            o_msg.header.frame_id = 'fcu_local'
            o_msg.pose.position.x, o_msg.pose.position.y, o_msg.pose.position.z = p_cam
            o_msg.pose.orientation.z = math.sin(yaw0 / 2.0)
            o_msg.pose.orientation.w = math.cos(yaw0 / 2.0)
            self.pub_origin.publish(o_msg)
        p0, r_v = self.origin
        pv = frames.rotate_vec(r_v, (p_cam[0] - p0[0], p_cam[1] - p0[1], p_cam[2] - p0[2]))
        q = frames.matrix_to_quat(frames.matmul(r_v, r_opt))
        t = msg.twist.twist.linear
        v_enu = frames.rotate_vec(r_flu, (t.x, t.y, t.z))
        vv = frames.rotate_vec(r_v, v_enu)

        out = Odometry()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = 'world'
        out.child_frame_id = 'world'
        out.pose.pose.position.x, out.pose.pose.position.y, out.pose.pose.position.z = pv
        oo = out.pose.pose.orientation
        oo.x, oo.y, oo.z, oo.w = q
        out.twist.twist.linear.x, out.twist.twist.linear.y, out.twist.twist.linear.z = vv
        out.pose.covariance = msg.pose.covariance
        self.pub_odom.publish(out)
        self.pub_prop.publish(out)


if __name__ == '__main__':
    rospy.init_node('fcu_odom_as_vins')
    FcuOdomAsVins()
    rospy.spin()
