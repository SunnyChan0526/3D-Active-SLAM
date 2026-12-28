"""replay_flight.sh with stub ROS commands, and landmark_report.py with fake messages."""
import os
import shutil
import socket
import stat
import subprocess
import sys
import tempfile
import unittest
from types import SimpleNamespace as NS

SETUP = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
sys.path.insert(0, SETUP)
import landmark_report as lr


def marker(x, y, z=1.0, action=0, color=(1, .5, 0)):
    return NS(action=action, pose=NS(position=NS(x=x, y=y, z=z)), color=NS(r=color[0], g=color[1], b=color[2]))


class ReportTest(unittest.TestCase):
    def test_last_landmarks_and_slc_goals(self):
        purple = (.7, 0, 1)
        points, slc = lr.summary([
            (lr.LANDMARKS, NS(markers=[marker(9, 9)])),
            (lr.GOAL, marker(1, 1)),                               # orange: frontier
            (lr.GOAL, marker(2, 3, color=purple)),
            (lr.GOAL, marker(2, 3, color=purple)),                 # same goal again
            (lr.GOAL, marker(5, 5, action=2, color=purple)),       # deleted
            (lr.LANDMARKS, NS(markers=[marker(0, 0, action=3), marker(1.2, 7.6), marker(1.2, 7.6),
                                       marker(1.3, 5.3)]))])
        self.assertEqual([p[:2] for p in points], [(1.2, 7.6), (1.3, 5.3)])
        self.assertEqual(slc, [(2, 3)])

    def test_ghost_pair_is_flagged(self):
        text = lr.report('x', [(lr.LANDMARKS, NS(markers=[marker(1.3, 5.3), marker(1.6, 3.6), marker(-6, 2)]))])
        self.assertIn('3 landmarks', text)
        self.assertEqual(text.count('same object?'), 1)
        self.assertIn('1.7 m apart', text)

    def test_slc_goal_positions_in_order(self):
        text = lr.report('x', [(lr.GOAL, marker(x, y, color=(.7, 0, 1))) for x, y in ((5, 1), (-2, 3.14), (5, 1))])
        self.assertIn('2 SLC goals', text)
        self.assertEqual(text.splitlines()[1:], ['  SLC goal 1: (5.0, 1.0)', '  SLC goal 2: (-2.0, 3.1)'])

    def test_no_landmarks(self):
        self.assertIn('0 landmarks, 0 SLC goals', lr.report('x', []))


class ReplayScriptTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        d = self.tmp.name
        shutil.copy(os.path.join(SETUP, 'replay_flight.sh'), d)
        open(os.path.join(d, 'source_active_slam.bash'), 'w').close()
        with open(os.path.join(d, 'landmark_report.py'), 'w') as f:
            f.write('import sys; print("REPORT", *sys.argv[1:])\n')
        self.bag, self.calls = os.path.join(d, 'in.bag'), os.path.join(d, 'calls')
        open(self.bag, 'w').close()
        bin_dir = os.path.join(d, 'bin')
        os.mkdir(bin_dir)
        for name in ('roscore', 'rosparam', 'roslaunch', 'rosbag', 'sleep'):
            path = os.path.join(bin_dir, name)
            with open(path, 'w') as f:
                f.write('#!/bin/bash\n')
                if name != 'sleep':
                    f.write('echo "%s $*" >> "%s"\n' % (name, self.calls))
                if name == 'roslaunch':
                    f.write('echo "Semantic YOLO: using GPU server"\necho "[NEAR-RATIO] a kept"\n'
                            'echo "[NEAR-RATIO] b REJECTED"\necho "[NEAR-RATIO] c kept"\n')
                if name in ('roscore', 'roslaunch') or name == 'rosbag':
                    f.write('[[ "$1" == play ]] || exec /bin/sleep 1\n')
                if name == 'sleep':
                    f.write('exec /bin/sleep 0.1\n')
            os.chmod(path, os.stat(path).st_mode | stat.S_IXUSR)
        self.path = bin_dir + os.pathsep + os.environ['PATH']

    def tearDown(self):
        self.tmp.cleanup()

    def run_script(self, *args, **env):
        p = subprocess.run(['bash', os.path.join(self.tmp.name, 'replay_flight.sh'), *args],
                           env=dict(os.environ, PATH=self.path, **env), stdout=subprocess.PIPE,
                           stderr=subprocess.STDOUT, universal_newlines=True, timeout=30)
        calls = ''
        if os.path.exists(self.calls):
            with open(self.calls) as f:
                calls = f.read()
        return p.returncode, p.stdout, calls

    def test_default_plays_recorded_detections_without_detection_nodes(self):
        out = os.path.join(self.tmp.name, 'out')
        code, text, calls = self.run_script(self.bag, out)
        self.assertEqual(code, 0, text)
        self.assertIn('redetect:=false', calls)
        play = [l for l in calls.splitlines() if l.startswith('rosbag play')][0]
        self.assertIn('/semantic_range_bearing_measurements', play)
        self.assertIn('REPORT %s %s.bag' % (self.bag, out), text)
        self.assertNotIn('near-pixel', text)

    def test_redetect_leaves_recorded_detections_out(self):
        with socket.socket() as s:
            s.bind(('127.0.0.1', 0))
            s.listen(1)
            code, text, calls = self.run_script(
                '--redetect', self.bag, self.bag + '.out.bag', '10', '20',
                ACTIVESLAM_YOLO_SERVER='127.0.0.1:%d' % s.getsockname()[1], REPLAY_ARGS='min_near_ratio:=0.3')
        self.assertEqual(code, 0, text)
        self.assertIn('redetect:=true min_near_ratio:=0.3', calls)
        play = [l for l in calls.splitlines() if l.startswith('rosbag play')][0]
        self.assertIn('-s 10 -u 20', play)
        self.assertIn('/camera/color/image_raw/compressed', play)
        for topic in ('/car_cuboids', '/semantic_range_bearing_measurements'):
            self.assertNotIn(topic, play)
        self.assertIn('2 kept, 1 rejected', text)
        self.assertNotIn('WARNING', text)

    def test_redetect_needs_the_yolo_server(self):
        with socket.socket() as s:   # bound but not listening: refused, or no answer at all
            s.bind(('127.0.0.1', 0))
            code, text, calls = self.run_script('--redetect', self.bag, 'x.bag',
                                                ACTIVESLAM_YOLO_SERVER='127.0.0.1:%d' % s.getsockname()[1])
        self.assertEqual((code, calls), (1, ''))
        self.assertIn('yolo_gpu.sh start', text)


if __name__ == '__main__':
    unittest.main()
