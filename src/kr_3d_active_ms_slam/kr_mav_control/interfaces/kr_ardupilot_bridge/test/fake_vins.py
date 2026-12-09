#!/usr/bin/env python3
"""Fake VINS for ArduCopter SITL (simulation only).

Turns SITL's ground truth (MAVLink SIM_STATE, read from MAVROS' raw mavlink/from
topic) into VINS-like odometry:
  - frame: gravity aligned, origin at the first sample, yaw rotated by ~yaw_offset
    from ENU (a real VINS world frame has an arbitrary heading)
  - header stamp = sample time, published ~delay seconds later (VINS latency)
  - Gaussian position noise ~noise (m)
  - orientation of the camera IMU optical frame (~sensor_frame 'optical', default),
    like the real D435i VINS config, or of the body FLU frame ('flu')
Publishes nav_msgs/Odometry on ~odom.
~pause (std_srvs/SetBool): true stops publishing, to simulate VINS loss.
"""
import collections
import math
import random
import struct
import rospy
from mavros_msgs.msg import Mavlink
from mavros_msgs.srv import CommandLong
from nav_msgs.msg import Odometry
from std_srvs.srv import SetBool, SetBoolResponse
from tf.transformations import quaternion_from_euler
from kr_ardupilot_bridge import frames

SIM_STATE_ID = 108
EARTH_R = 6378137.0


def parse_sim_state(msg):
    """Returns (roll, pitch, yaw NED, lat deg, lon deg, alt m, vn, ve, vd) or None."""
    raw = struct.pack('<%dQ' % len(msg.payload64), *msg.payload64)[:msg.len].ljust(92, b'\0')
    f = struct.unpack_from('<21f', raw, 0)
    lat_i, lon_i = struct.unpack_from('<2i', raw, 84)
    return f[4], f[5], f[6], lat_i * 1e-7, lon_i * 1e-7, f[15], f[18], f[19], f[20]


class FakeVins(object):
    def __init__(self):
        self.delay = rospy.get_param('~delay', 0.08)
        self.noise = rospy.get_param('~noise', 0.01)
        self.yaw_offset = rospy.get_param('~yaw_offset', 0.6)
        self.rate = rospy.get_param('~rate', 30.0)
        # 'optical': orientation of the D435i IMU optical frame, as the real VINS config reports it
        sensor_frame = rospy.get_param('~sensor_frame', 'optical')
        self.flu_to_sensor = (None if sensor_frame == 'flu'
                              else frames.transpose(frames.sensor_from_flu(sensor_frame)))
        self.origin = None
        self.paused = False
        self.last_pub = 0.0
        self.queue = collections.deque()
        self.pub = rospy.Publisher('~odom', Odometry, queue_size=10)
        rospy.Service('~pause', SetBool, self.pause)
        rospy.Subscriber(rospy.get_param('~mavlink_topic', '/mavlink/from'), Mavlink, self.mavlink_cb,
                         queue_size=50, tcp_nodelay=True)
        rospy.Timer(rospy.Duration(0.005), self.flush)
        self.request_timer = rospy.Timer(rospy.Duration(2.0), self.request_stream)
        self.got_sample = False

    def request_stream(self, _evt):
        if self.got_sample:
            self.request_timer.shutdown()
            return
        try:
            cmd = rospy.ServiceProxy('/mavros/cmd/command', CommandLong)
            cmd(command=511, param1=SIM_STATE_ID, param2=1e6 / 50.0)  # MAV_CMD_SET_MESSAGE_INTERVAL
        except (rospy.ServiceException, rospy.ROSException) as e:
            rospy.logwarn_throttle(10, 'fake_vins: SIM_STATE request failed: %s' % e)

    def pause(self, req):
        self.paused = req.data
        return SetBoolResponse(True, 'paused' if req.data else 'running')

    def mavlink_cb(self, msg):
        if msg.msgid != SIM_STATE_ID:
            return
        self.got_sample = True
        now = rospy.get_time()
        if now - self.last_pub < 1.0 / self.rate - 1e-3:
            return
        self.last_pub = now
        roll, pitch, yaw_ned, lat, lon, alt, vn, ve, vd = parse_sim_state(msg)
        if self.origin is None:
            self.origin = (lat, lon, alt)
            rospy.loginfo('fake_vins: origin %.7f %.7f %.2f, yaw offset %.2f rad' % (lat, lon, alt,
                                                                                    self.yaw_offset))
        lat0, lon0, alt0 = self.origin
        e = math.radians(lon - lon0) * EARTH_R * math.cos(math.radians(lat0))
        n = math.radians(lat - lat0) * EARTH_R
        u = alt - alt0
        c, s = math.cos(-self.yaw_offset), math.sin(-self.yaw_offset)
        odom = Odometry()
        odom.header.stamp = rospy.Time.from_sec(now)
        odom.header.frame_id = 'world'
        odom.child_frame_id = 'body'
        p = odom.pose.pose.position
        p.x = c * e - s * n + random.gauss(0, self.noise)
        p.y = s * e + c * n + random.gauss(0, self.noise)
        p.z = u + random.gauss(0, self.noise)
        yaw = math.pi / 2 - yaw_ned - self.yaw_offset  # NED/FRD -> ENU/FLU, then into the VINS frame
        q = quaternion_from_euler(roll, -pitch, yaw)
        if self.flu_to_sensor is not None:  # report the camera IMU (optical) frame like real VINS
            q = frames.matrix_to_quat(frames.matmul(frames.quat_to_matrix(*q), self.flu_to_sensor))
        o = odom.pose.pose.orientation
        o.x, o.y, o.z, o.w = q
        v = odom.twist.twist.linear  # world frame, as VINS publishes it
        v.x = c * ve - s * vn
        v.y = s * ve + c * vn
        v.z = -vd
        self.queue.append((now + self.delay, odom))

    def flush(self, _evt):
        now = rospy.get_time()
        while self.queue and self.queue[0][0] <= now:
            _, odom = self.queue.popleft()
            if not self.paused:
                self.pub.publish(odom)


if __name__ == '__main__':
    rospy.init_node('fake_vins')
    FakeVins()
    rospy.spin()
