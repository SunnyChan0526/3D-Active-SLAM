"""rviz_guard.py against a fake ROS master and a fake RViz (real XML-RPC, no ROS needed)."""
import os
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from xmlrpc.server import SimpleXMLRPCServer

GUARD = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'laptop', 'rviz_guard.py')
GOOD, LOST, BROKEN = '/planning_vis/local_goal_point', '/planning_vis/viewpoints', '/bad_type'
NODE, NODE_URI = '/exploration_node', 'http://10.0.0.1:4000/'

# Connected to GOOD only; accepts publisherUpdate except for BROKEN; logs starts and updates.
FAKE_RVIZ = r'''
import sys, xmlrpc.client
from xmlrpc.server import SimpleXMLRPCServer
master, log = sys.argv[1], sys.argv[2]
name = '/' + [a for a in sys.argv if a.startswith('__name:=')][0][8:]
links = {%r: [%r]}
def write(s):
    with open(log, 'a') as f: f.write(s + '\n')
def update(caller, topic, uris):
    write('update %%s %%s' %% (topic, uris))
    if topic != %r: links[topic] = uris
    return [1, '', 0]
def bus(caller):
    return [1, '', [[i, u, 'i', 'TCPROS', t, True, ''] for i, (t, us) in enumerate(links.items()) for u in us]]
s = SimpleXMLRPCServer(('127.0.0.1', 0), logRequests=False, allow_none=True)
s.register_function(update, 'publisherUpdate'); s.register_function(bus, 'getBusInfo')
xmlrpc.client.ServerProxy(master).register(name, 'http://127.0.0.1:%%d/' %% s.server_address[1])
write('start ' + name)
s.serve_forever()
''' % (GOOD, NODE_URI, BROKEN)


class Master:
    def __init__(self, port=0):
        self.rviz = {}
        self.server = SimpleXMLRPCServer(('127.0.0.1', port), logRequests=False, allow_none=True)
        self.port = self.server.server_address[1]
        for f in (self.lookupNode, self.getSystemState, self.register):
            self.server.register_function(f)
        threading.Thread(target=self.server.serve_forever, daemon=True).start()

    def register(self, name, uri):
        self.rviz[name] = uri
        return 1

    def lookupNode(self, caller, name):
        uri = NODE_URI if name == NODE else self.rviz.get(name)
        return [1, '', uri] if uri else [-1, 'unknown node', '']

    def getSystemState(self, caller):
        topics = [GOOD, LOST, BROKEN]
        return [1, '', [[[t, [NODE]] for t in topics],
                        [[t, list(self.rviz)] for t in topics + ['/no_publisher']], []]]

    def close(self):
        self.server.shutdown()
        self.server.server_close()


class RvizGuardTest(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.TemporaryDirectory()
        self.log = os.path.join(self.dir.name, 'log')
        fake = os.path.join(self.dir.name, 'fake_rviz.py')
        with open(fake, 'w') as f:
            f.write(FAKE_RVIZ)
        self.master = Master()
        uri = 'http://127.0.0.1:%d' % self.master.port
        env = dict(os.environ, ROS_MASTER_URI=uri, RVIZ_GUARD_PERIOD='0.2', PYTHONIOENCODING='utf-8')
        self.guard = subprocess.Popen([sys.executable, GUARD, sys.executable, fake, uri, self.log],
                                      env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        self.wait(lambda: self.count('start') == 1)

    def tearDown(self):
        if self.guard.poll() is None:
            self.guard.terminate()
        self.guard.communicate(timeout=15)
        self.master.close()
        self.dir.cleanup()

    def lines(self):
        try:
            with open(self.log) as f:
                return f.read().splitlines()
        except FileNotFoundError:
            return []

    def count(self, prefix):
        return sum(l.startswith(prefix) for l in self.lines())

    def wait(self, condition, timeout=10):
        end = time.time() + timeout
        while not condition():
            self.assertLess(time.time(), end, 'timeout; log: %s' % self.lines())
            time.sleep(0.05)

    def test_missed_topic_is_reconnected_without_restart(self):
        self.wait(lambda: self.count('update ' + BROKEN) == 5)
        time.sleep(1)
        self.assertEqual(self.count('update ' + LOST), 1)      # one resend was enough
        self.assertEqual(self.count('update ' + GOOD), 0)      # healthy topic untouched
        self.assertEqual(self.count('update ' + BROKEN), 5)    # stops trying
        self.assertEqual(self.count('start'), 1)
        self.guard.terminate()
        text = self.guard.communicate(timeout=15)[0].decode('utf-8')
        self.assertIn('已接上：' + LOST, text)
        self.assertIn('請關掉 RViz 重開：' + BROKEN, text)

    def test_wifi_outage_keeps_rviz_and_new_master_restarts_it(self):
        self.wait(lambda: self.count('update ' + LOST) == 1)
        port, known = self.master.port, self.master.rviz
        self.master.close()
        time.sleep(1)
        self.master = Master(port)          # same master back: still knows RViz
        self.master.rviz = known
        time.sleep(1)
        self.assertEqual(self.count('start'), 1)
        self.master.close()
        self.master = Master(port)          # restarted master: knows nobody
        self.wait(lambda: self.count('start') == 2)
        self.wait(lambda: self.count('update ' + LOST) == 2)
        time.sleep(1)
        self.assertEqual(self.count('start'), 2)

    def test_closing_rviz_ends_the_guard(self):
        subprocess.run(['pkill', '-TERM', '-P', str(self.guard.pid)], check=True)
        self.assertIsNotNone(self.guard.wait(5))
        self.assertEqual(self.count('start'), 1)


if __name__ == '__main__':
    unittest.main()
