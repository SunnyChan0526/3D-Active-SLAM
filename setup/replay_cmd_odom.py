#!/usr/bin/env python3
"""Odometry for the trackers in setup/replay_autonomous.sh: an ideal vehicle that is wherever the
last position command puts it (the recorded pose until the first command).

In an open-loop replay the recorded pose does not follow the trackers, and trackers_manager latches
"critical safety" (stopping policy, every later transition refused) as soon as the command is 0.7 m
from its odometry, which happened on the first trajectory (2026-12-30). Fed this instead, the
trackers run as if the vehicle followed them, while the planner keeps planning from the recorded
pose.
"""
import rospy
from nav_msgs.msg import Odometry
from kr_mav_msgs.msg import PositionCommand
from tf.transformations import quaternion_from_euler

last_cmd = None


def on_cmd(msg):
    global last_cmd
    last_cmd = msg


def on_odom(msg):
    if last_cmd is not None:
        c = last_cmd
        msg.pose.pose.position = c.position
        q = quaternion_from_euler(0.0, 0.0, c.yaw)
        msg.pose.pose.orientation.x, msg.pose.pose.orientation.y = q[0], q[1]
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = q[2], q[3]
        msg.twist.twist.linear = c.velocity  # trackers read velocity in the world frame
        msg.twist.twist.angular.x = msg.twist.twist.angular.y = 0.0
        msg.twist.twist.angular.z = c.yaw_dot
    pub.publish(msg)


rospy.init_node('replay_cmd_odom')
pub = rospy.Publisher('/replay/cmd_odom', Odometry, queue_size=10)
rospy.Subscriber('/quadrotor/position_cmd', PositionCommand, on_cmd, queue_size=1)
rospy.Subscriber('/vins_estimator/imu_propagate_body', Odometry, on_odom, queue_size=10)
rospy.spin()
