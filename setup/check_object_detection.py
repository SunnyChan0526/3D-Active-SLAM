#!/usr/bin/env python3
"""Check what the semantic YOLO sees, live: is my chair detected as a chair?

Uses the same model path as the pipeline (rgb_sem_segmentation/detect.py): the GPU
YOLO server when ACTIVESLAM_YOLO_SERVER is set (docker/run.sh on Jetson), else the
local yolov8x-seg.pt, with the same default thresholds. Only chair, dining table
and tv become landmarks; everything else is ignored by SLAM.

Needs the camera running (roslaunch realsense2_camera rs_camera.launch).
Prints one line per frame and publishes the overlay on /object_check/image
(view it with: rosrun rqt_image_view rqt_image_view /object_check/image).
At exit (Ctrl+C) prints how often each class was seen.

  python3 setup/check_object_detection.py [rate_hz]
"""
import collections
import os
import sys
import time

import cv2
import numpy as np
import rospkg
import rospy
from cv_bridge import CvBridge
from sensor_msgs.msg import Image

LANDMARK = {'chair', 'dining table', 'tv'}   # detect.py self.cls
COLOURS = {'chair': (0, 200, 0), 'dining table': (255, 150, 0), 'tv': (200, 0, 200)}


def load_model():
    server = os.environ.get('ACTIVESLAM_YOLO_SERVER', '')
    if server:
        sys.path.insert(0, rospkg.RosPack().get_path('rgb_sem_segmentation') + '/src')
        from remote_yolo import RemoteYOLO
        print('YOLO: GPU server %s (same as the pipeline)' % server)
        return RemoteYOLO(server)
    from ultralytics import YOLO
    path = rospkg.RosPack().get_path('rgb_sem_segmentation') + '/models/yolov8x-seg.pt'
    print('YOLO: local %s (slow on CPU)' % path)
    return YOLO(path)


def main():
    rate = float(sys.argv[1]) if len(sys.argv) > 1 else 2.0
    rospy.init_node('object_check', anonymous=True)
    model = load_model()
    bridge = CvBridge()
    pub = rospy.Publisher('/object_check/image', Image, queue_size=1)
    latest = {}
    rospy.Subscriber('/camera/color/image_raw', Image, lambda m: latest.update(img=m), queue_size=1,
                     buff_size=2 ** 24)
    frames = 0
    seen = collections.Counter()
    best = collections.defaultdict(float)
    print('Point the camera at the chair. Ctrl+C to stop.\n')
    try:
        while not rospy.is_shutdown():
            t = time.time()
            msg = latest.pop('img', None)
            if msg is None:
                time.sleep(0.05)
                continue
            img = bridge.imgmsg_to_cv2(msg, 'bgr8')
            res = model.predict(img, show=False)[0]
            frames += 1
            found = []
            overlay = img.copy()
            for i in range(len(res)):
                name = model.names[int(res.boxes.cls[i])]
                conf = float(res.boxes.conf[i])
                found.append((name, conf))
                mask = cv2.resize(res.masks.masks[i].cpu().numpy(), (img.shape[1], img.shape[0]),
                                  interpolation=cv2.INTER_NEAREST) > 0.5
                colour = COLOURS.get(name, (128, 128, 128))
                overlay[mask] = (0.5 * overlay[mask] + 0.5 * np.array(colour)).astype(np.uint8)
                ys, xs = np.nonzero(mask)
                if len(xs):
                    cv2.putText(overlay, '%s %.2f%s' % (name, conf, '' if name in LANDMARK else ' (ignored)'),
                                (int(xs.mean()) - 40, int(ys.mean())), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                                (255, 255, 255), 2)
            for name in set(n for n, _ in found):
                seen[name] += 1
                best[name] = max(best[name], max(c for n, c in found if n == name))
            out = bridge.cv2_to_imgmsg(overlay, 'bgr8')
            out.header = msg.header
            pub.publish(out)
            chairs = [c for n, c in found if n == 'chair']
            head = 'CHAIR x%d (%s)' % (len(chairs), ', '.join('%.2f' % c for c in chairs)) if chairs else 'no chair'
            others = ', '.join('%s %.2f' % (n, c) for n, c in found if n != 'chair') or '-'
            print('[%4d] %-28s | other: %s' % (frames, head, others), flush=True)
            time.sleep(max(0.0, 1.0 / rate - (time.time() - t)))
    except KeyboardInterrupt:
        pass
    print('\n%d frames. Seen in how many frames (best confidence):' % frames)
    for name, n in seen.most_common():
        print('  %-14s %4d  %5.1f%%  best %.2f%s' % (name, n, 100.0 * n / max(frames, 1), best[name],
                                                    '' if name in LANDMARK else '  (not a landmark class)'))


if __name__ == '__main__':
    main()
