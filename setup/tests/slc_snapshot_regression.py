#!/usr/bin/env python3
"""Regression: loop_closure_submap_node.py trajectory/landmark callback race.

rospy runs each subscriber callback in its own thread. Before the fix the
landmark callback read robot_history_positions_with_inds_array twice in one
expression while the trajectory callback replaced it, raising
"ValueError: operands could not be broadcast together with shapes (502,) (503,)"
(11 times in setup/runs/20261207_134621_1/console.log).

This hammers both callbacks from two threads with a growing trajectory and
fails if any exception escapes. No ROS master is needed: rospy is stubbed.

Usage (inside the activeslam container, where ROS and the Python venv are sourced):
  docker/run.sh python3 setup/tests/slc_snapshot_regression.py [path/to/loop_closure_submap_node.py]
Needs numpy, scikit-learn, scipy, matplotlib. Uses the real visualization_msgs
when ROS is sourced, and falls back to minimal stand-ins otherwise.
"""
import importlib.util
import os
import sys
import threading
import traceback
import types

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_NODE = os.path.join(
    HERE, '..', '..', 'src', 'kr_3d_active_ms_slam', 'generic_sloam',
    'scan2shape_launch', 'script', 'loop_closure_submap_node.py')


def stub_ros():
    rospy = types.ModuleType('rospy')
    rospy.get_param = lambda name, default=None: default
    rospy.loginfo = lambda *a, **k: None
    rospy.Subscriber = lambda *a, **k: None

    class Pub:
        def publish(self, msg):
            pass
    rospy.Publisher = lambda *a, **k: Pub()

    class Time:
        @staticmethod
        def now():
            return 0
    rospy.Time = Time
    sys.modules['rospy'] = rospy

    try:  # real message classes when ROS is sourced (no master needed)
        from visualization_msgs.msg import Marker, MarkerArray
        import geometry_msgs.msg  # noqa: F401
        return Marker, MarkerArray
    except ImportError:
        pass

    class Obj:
        def __init__(self, *a, **k):
            for key, value in zip(('x', 'y', 'z'), a):
                setattr(self, key, value)

    class Marker(Obj):
        ARROW = CUBE = SPHERE = CYLINDER = LINE_LIST = MESH_RESOURCE = ADD = DELETEALL = 0

        def __init__(self):
            self.header = Obj()
            self.pose = Obj()
            self.pose.position = Obj(0.0, 0.0, 0.0)
            self.pose.orientation = Obj()
            self.scale = Obj()
            self.color = Obj()
            self.points = []
            self.id = 0

    class MarkerArray:
        def __init__(self):
            self.markers = []

    vis = types.ModuleType('visualization_msgs')
    vis_msg = types.ModuleType('visualization_msgs.msg')
    vis_msg.Marker, vis_msg.MarkerArray = Marker, MarkerArray
    geo = types.ModuleType('geometry_msgs')
    geo_msg = types.ModuleType('geometry_msgs.msg')
    geo_msg.Point = Obj
    sys.modules.update({'visualization_msgs': vis, 'visualization_msgs.msg': vis_msg,
                        'geometry_msgs': geo, 'geometry_msgs.msg': geo_msg})
    return Marker, MarkerArray


def main():
    node_path = os.path.abspath(sys.argv[1] if len(sys.argv) > 1 else DEFAULT_NODE)
    Marker, MarkerArray = stub_ros()
    spec = importlib.util.spec_from_file_location('slc_node_under_test', node_path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    # The node prints a lot per callback; keep the test output readable.
    devnull = open(os.devnull, 'w')
    real_stdout, sys.stdout = sys.stdout, devnull
    node = module.LoopClosureSubmapNode()

    def trajectory(n):
        msg = MarkerArray()
        for i in range(n):
            m = Marker()
            m.pose.position.x, m.pose.position.y, m.pose.position.z = 0.05 * i, 0.0, 0.01 * (i % 7)
            m.id = i
            msg.markers.append(m)
        return msg

    # Five chairs from run 20261207_134621_1, so clustering actually runs.
    landmarks = MarkerArray()
    for x, y, z in [(-0.41, 3.76, -0.20), (0.48, 4.18, -0.39), (-1.24, 3.62, -0.15),
                    (0.76, 5.40, -0.05), (-0.94, 1.50, -0.53)]:
        m = Marker()
        m.pose.position.x, m.pose.position.y, m.pose.position.z = x, y, z
        landmarks.markers.append(m)

    errors = []
    stop = threading.Event()
    trajectories = [trajectory(n) for n in range(400, 700)]

    def writer():
        try:
            while not stop.is_set():
                for msg in trajectories:
                    node.robot_trajectory_cb(msg)
        except Exception:
            errors.append(traceback.format_exc())

    node.robot_trajectory_cb(trajectories[0])
    thread = threading.Thread(target=writer, daemon=True)
    thread.start()
    iterations = 3000
    try:
        for _ in range(iterations):
            try:
                node.semantic_map_cb(landmarks)
            except Exception:
                errors.append(traceback.format_exc())
                if len(errors) >= 5:
                    break
    finally:
        stop.set()
        thread.join(timeout=10)
        sys.stdout = real_stdout
    if errors:
        print('FAIL: %d exception(s) while callbacks ran concurrently. First one:' % len(errors))
        print(errors[0])
        return 1
    print('PASS: %d landmark callbacks ran against a concurrently replaced trajectory without errors.'
          % iterations)
    return 0


if __name__ == '__main__':
    sys.exit(main())
