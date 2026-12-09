#!/usr/bin/env python3
"""Republish VINS odometry with the vehicle body frame (FLU) as child frame.

  ~input  (nav_msgs/Odometry) VINS odometry, child frame = VINS IMU frame
  ~output (nav_msgs/Odometry) same pose origin and world frame, orientation of
          the vehicle body (x forward, y left, z up)

Params:
  ~sensor_frame  'optical' (D435i IMU: x right, y down, z forward) or 'flu'
  ~mount_rpy     [roll, pitch, yaw] of the camera relative to the body, rad
                 (e.g. [0, 0.26, 0] for 15 deg tilted down)
Position, world-frame linear velocity and covariance are passed through.
Angular velocity (body frame) is rotated into the vehicle body frame.
"""
import rospy
from nav_msgs.msg import Odometry
from kr_ardupilot_bridge import frames


class VinsBodyOdom(object):
    def __init__(self):
        sensor_frame = rospy.get_param('~sensor_frame', 'optical')
        mount = rospy.get_param('~mount_rpy', [0.0, 0.0, 0.0])
        self.child_frame = rospy.get_param('~child_frame_id', 'body_flu')
        self.r = frames.sensor_from_flu(sensor_frame, tuple(mount))
        self.r_t = frames.transpose(self.r)
        self.pub = rospy.Publisher('~output', Odometry, queue_size=10, tcp_nodelay=True)
        rospy.Subscriber('~input', Odometry, self.cb, queue_size=10, tcp_nodelay=True)
        rospy.loginfo('vins_body_odom: sensor_frame %s, mount_rpy %s', sensor_frame, mount)

    def cb(self, msg):
        o = msg.pose.pose.orientation
        x, y, z, w = frames.to_body((o.x, o.y, o.z, o.w), self.r)
        msg.pose.pose.orientation.x, msg.pose.pose.orientation.y = x, y
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = z, w
        a = msg.twist.twist.angular
        a.x, a.y, a.z = frames.rotate_vec(self.r_t, (a.x, a.y, a.z))
        msg.child_frame_id = self.child_frame
        self.pub.publish(msg)


if __name__ == '__main__':
    rospy.init_node('vins_body_odom')
    VinsBodyOdom()
    rospy.spin()
