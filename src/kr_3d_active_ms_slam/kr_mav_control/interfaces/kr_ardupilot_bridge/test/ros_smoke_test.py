#!/usr/bin/env python3
"""ROS smoke test: feed fake VINS odometry and PositionCommand to a running
ardupilot_bridge and check what it sends to MAVROS. Needs a ROS master and the
bridge started with ~odom:=/fake/odom ~position_cmd:=/fake/position_cmd _required_mode:=''
(no FC here, so no GUIDED mode)."""
import sys
import rospy
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import PositionTarget
from nav_msgs.msg import Odometry
from kr_mav_msgs.msg import PositionCommand

rospy.init_node('bridge_smoke_test')
odom_pub = rospy.Publisher('/fake/odom', Odometry, queue_size=10)
cmd_pub = rospy.Publisher('/fake/position_cmd', PositionCommand, queue_size=10)
got_sp, got_vision = [], []
rospy.Subscriber('/mavros/setpoint_raw/local', PositionTarget, got_sp.append)
rospy.Subscriber('/mavros/vision_pose/pose', PoseStamped, got_vision.append)
rospy.sleep(1.0)


def run(seconds, target, send_odom=True, send_cmd=True):
    del got_sp[:]
    del got_vision[:]
    end = rospy.get_time() + seconds
    r = rospy.Rate(30)
    while rospy.get_time() < end:
        if send_odom:
            o = Odometry()
            o.header.stamp = rospy.Time.now()
            o.header.frame_id = 'world'
            o.pose.pose.position.x, o.pose.pose.position.y, o.pose.pose.position.z = 0.0, 0.0, 1.0
            o.pose.pose.orientation.w = 1.0
            odom_pub.publish(o)
        if send_cmd:
            c = PositionCommand()
            c.header.stamp = rospy.Time.now()
            c.position.x, c.position.y, c.position.z = target
            c.velocity.x, c.velocity.y = 3.0, 4.0
            c.yaw = 0.5
            cmd_pub.publish(c)
        r.sleep()
    return list(got_sp), list(got_vision)


fails = []
sp, vis = run(1.5, (0.3, 0.2, 1.0))
if not sp:
    fails.append('normal: no setpoint')
else:
    s = sp[-1]
    v = (s.velocity.x ** 2 + s.velocity.y ** 2) ** 0.5
    print('normal: %d setpoints, %d vision; pos (%.2f,%.2f,%.2f) |v| %.2f yaw %.2f mask %d frame %d'
          % (len(sp), len(vis), s.position.x, s.position.y, s.position.z, v, s.yaw, s.type_mask, s.coordinate_frame))
    if abs(v - 0.5) > 1e-6 or abs(s.position.x - 0.3) > 1e-6 or s.coordinate_frame != 1:
        fails.append('normal: wrong content')
if not vis:
    fails.append('normal: vision not forwarded')

sp, _ = run(1.0, (0.3, 5.0, 1.0))
print('outside geofence: %d setpoints' % len(sp))
if sp:
    fails.append('geofence: setpoints were sent')

sp, _ = run(1.0, (2.5, 0.0, 1.0))
print('target 2.5 m away: %d setpoints' % len(sp))
if sp:
    fails.append('jump: setpoints were sent')

sp, vis = run(1.0, (0.3, 0.2, 1.0), send_odom=False)
late = [s for s in sp if s.header.stamp.to_sec() > rospy.get_time() - 0.6]
print('vision stopped: %d setpoints in the last 0.6 s' % len(late))
if late:
    fails.append('vision loss: setpoints still sent')

sp, _ = run(1.0, (0.3, 0.2, 1.0), send_cmd=False)
late = [s for s in sp if s.header.stamp.to_sec() > rospy.get_time() - 0.6]
print('commands stopped: %d setpoints in the last 0.6 s' % len(late))
if late:
    fails.append('cmd loss: setpoints still sent')

print('FAIL: ' + '; '.join(fails) if fails else 'PASS')
sys.exit(1 if fails else 0)
