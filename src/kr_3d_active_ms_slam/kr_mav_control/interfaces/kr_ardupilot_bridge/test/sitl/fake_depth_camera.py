#!/usr/bin/env python3
"""Fake D435i depth camera for SITL: renders the boxes of world.yaml from the camera pose.

Input  /vins_estimator/odometry  (fcu_odom_as_vins: camera IMU optical frame, planner world)
Output /camera/depth/image_rect_raw (16UC1, mm, 640x480, stamped with the odometry it was
       rendered from) and /camera/depth/camera_info, at ~rate Hz;
       /sitl/world (visualization_msgs/MarkerArray, latched) to show the room in RViz.

The intrinsics are the ones in mapper_flight.yaml. Rays are cast every ~step pixels and each
value fills a step x step block (the mapper reads every 2nd pixel anyway).
"""
import numpy as np
import rospy
import yaml
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CameraInfo, Image
from visualization_msgs.msg import Marker, MarkerArray

W, H = 640, 480
FX = FY = 387.519287109375
CX, CY = 318.8871154785156, 240.7676544189453


def quat_to_matrix(x, y, z, w):
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class FakeDepth(object):
    def __init__(self):
        world = yaml.safe_load(open(rospy.get_param('~world')))
        self.names = list(world['boxes'].keys())
        boxes = np.array([world['boxes'][n] for n in self.names], dtype=np.float64)
        self.bmin, self.bmax = boxes[:, :3], boxes[:, 3:]
        self.step = int(rospy.get_param('~step', 4))
        self.max_range = rospy.get_param('~max_range', 10.0)
        self.period = 1.0 / rospy.get_param('~rate', 10.0)
        us = np.arange(self.step // 2, W, self.step)
        vs = np.arange(self.step // 2, H, self.step)
        uu, vv = np.meshgrid(us, vs)
        # ray directions in the optical frame with z = 1, so ray parameter t = depth
        self.rays = np.stack([(uu - CX) / FX, (vv - CY) / FY, np.ones_like(uu, dtype=np.float64)], -1).reshape(-1, 3)
        self.grid_shape = uu.shape
        self.last = 0.0
        self.pub = rospy.Publisher('/camera/depth/image_rect_raw', Image, queue_size=2)
        self.info_pub = rospy.Publisher('/camera/depth/camera_info', CameraInfo, queue_size=2)
        self.world_pub = rospy.Publisher('/sitl/world', MarkerArray, queue_size=1, latch=True)
        self.publish_world()
        rospy.Subscriber('/vins_estimator/odometry', Odometry, self.cb, queue_size=1, buff_size=2 ** 20)

    def render(self, p, r):
        d = self.rays.dot(r.T)                         # world directions, (N, 3)
        with np.errstate(divide='ignore', invalid='ignore'):
            inv = 1.0 / d
            t1 = (self.bmin[None, :, :] - p) * inv[:, None, :]   # (N, B, 3)
            t2 = (self.bmax[None, :, :] - p) * inv[:, None, :]
        tmin = np.nanmax(np.minimum(t1, t2), axis=2)
        tmax = np.nanmin(np.maximum(t1, t2), axis=2)
        hit = (tmax >= np.maximum(tmin, 0.0))
        t = np.where(hit, np.maximum(tmin, 0.0), np.inf).min(axis=1)
        t[~np.isfinite(t) | (t > self.max_range)] = 0.0
        depth = (t * 1000.0).astype(np.uint16).reshape(self.grid_shape)
        return np.repeat(np.repeat(depth, self.step, 0), self.step, 1)[:H, :W]

    def cb(self, msg):
        now = rospy.get_time()
        if now - self.last < self.period:
            return
        self.last = now
        q, pp = msg.pose.pose.orientation, msg.pose.pose.position
        img = self.render(np.array([pp.x, pp.y, pp.z]), quat_to_matrix(q.x, q.y, q.z, q.w))
        out = Image()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = 'camera_depth_optical_frame'
        out.height, out.width = img.shape
        out.encoding = '16UC1'
        out.step = img.shape[1] * 2
        out.data = np.ascontiguousarray(img).tobytes()
        self.pub.publish(out)
        info = CameraInfo()
        info.header = out.header
        info.height, info.width = H, W
        info.distortion_model = 'plumb_bob'
        info.D = [0.0] * 5
        info.K = [FX, 0, CX, 0, FY, CY, 0, 0, 1]
        info.R = [1, 0, 0, 0, 1, 0, 0, 0, 1]
        info.P = [FX, 0, CX, 0, 0, FY, CY, 0, 0, 0, 1, 0]
        self.info_pub.publish(info)

    def publish_world(self):
        arr = MarkerArray()
        for i, name in enumerate(self.names):
            if name in ('ceiling',):
                continue
            m = Marker()
            m.header.frame_id = 'world'
            m.ns, m.id, m.type, m.action = 'sitl_world', i, Marker.CUBE, Marker.ADD
            c = (self.bmin[i] + self.bmax[i]) / 2.0
            s = self.bmax[i] - self.bmin[i]
            m.pose.position.x, m.pose.position.y, m.pose.position.z = c
            m.pose.orientation.w = 1.0
            m.scale.x, m.scale.y, m.scale.z = s
            wall = name.startswith(('wall', 'floor'))
            m.color.r, m.color.g, m.color.b, m.color.a = (0.6, 0.6, 0.6, 0.15) if wall else (0.9, 0.5, 0.1, 0.5)
            arr.markers.append(m)
        self.world_pub.publish(arr)


if __name__ == '__main__':
    rospy.init_node('fake_depth_camera')
    FakeDepth()
    rospy.spin()
