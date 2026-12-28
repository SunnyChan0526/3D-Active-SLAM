#!/usr/bin/env python3
"""Run RViz and keep its topic connections alive: rviz_guard.py rviz -d file.rviz

RViz subscribes once and then relies on the ROS master to tell it about each new publisher.
If that one message is lost (Wi-Fi hiccup while the Jetson stack starts), the topic stays empty
for the whole flight although the Jetson publishes it. In the 2026-12-23 16:12 video the
viewpoints, frontiers and occupancy map were missing this way or a similar one, while other
topics of the same node were shown.

Every 3 s this compares the publishers the master lists for RViz's topics with the connections
RViz reports, and:
  - publisher not connected in two checks in a row: sends RViz the publisher list again (the
    same publisherUpdate call the master makes), RViz keeps running;
  - the master no longer knows RViz (the Jetson stack was restarted): restarts RViz.
A master that does not answer (Wi-Fi down) changes nothing. It cannot see a topic that is
connected but silent, or a display that is unticked. Standard library only.
"""
import http.client
import os
import signal
import subprocess
import sys
import time
import xmlrpc.client

PERIOD = float(os.environ.get('RVIZ_GUARD_PERIOD', 3.0))
MAX_TRIES = 5      # resends per topic before asking the user to act
CALLER = '/rviz_guard'


class Transport(xmlrpc.client.Transport):
    def make_connection(self, host):
        return http.client.HTTPConnection(host, timeout=4.0)


def proxy(uri):
    return xmlrpc.client.ServerProxy(uri, transport=Transport())


def say(text):
    print('\033[33m【RViz】{} {}\033[0m'.format(time.strftime('%H:%M:%S'), text), flush=True)


class Guard:
    def __init__(self, command, master_uri):
        self.command = command
        self.master_uri = master_uri
        self.start()

    def start(self):
        self.name = '/rviz_laptop_{}_{}'.format(os.getpid(), int(time.time() * 1000))
        self.seen = False      # the master has listed this RViz at least once
        self.unknown = 0       # checks in a row in which the master did not know it
        self.missing = {}      # topic -> checks in a row with a publisher not connected
        self.gave_up = set()
        self.process = subprocess.Popen(self.command + ['__name:=' + self.name[1:]])

    def stop(self):
        if self.process.poll() is None:
            self.process.send_signal(signal.SIGINT)
            try:
                self.process.wait(8)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait()

    def check(self):
        """One comparison. Network errors propagate; the caller ignores them."""
        master = proxy(self.master_uri)
        code, _, rviz_uri = master.lookupNode(CALLER, self.name)
        if code != 1:
            self.unknown += 1
            if self.seen and self.unknown >= 2:
                say('Jetson 的 ROS master 重開了，重新啟動 RViz…')
                self.stop()
                self.start()
            return
        self.seen, self.unknown = True, 0

        code, message, state = master.getSystemState(CALLER)
        if code != 1:
            raise RuntimeError(message)
        publishers = dict(state[0])
        topics = [t for t, nodes in state[1] if self.name in nodes]
        uris = {}
        for node in {n for t in topics for n in publishers.get(t, []) if n != self.name}:
            code, _, uri = master.lookupNode(CALLER, node)
            if code == 1:
                uris[node] = uri

        rviz = proxy(rviz_uri)
        code, message, bus = rviz.getBusInfo(CALLER)
        if code != 1:
            raise RuntimeError(message)
        # roscpp row: [id, publisher XML-RPC URI, 'i', transport, topic, connected, ...]
        linked = {(row[4], row[1].rstrip('/')) for row in bus if row[2] == 'i'}

        resent, failed = [], []
        for topic in topics:
            current = [uris[n] for n in publishers.get(topic, []) if n in uris]
            if all((topic, uri.rstrip('/')) in linked for uri in current):
                if topic in self.gave_up or self.missing.get(topic, 0) >= 2:
                    say('已接上：' + topic)
                self.missing.pop(topic, None)
                self.gave_up.discard(topic)
                continue
            count = self.missing[topic] = self.missing.get(topic, 0) + 1
            if count < 2 or topic in self.gave_up:
                continue   # a new publisher normally connects by itself within a check
            if count > MAX_TRIES + 1:
                self.gave_up.add(topic)
                failed.append(topic)
                continue
            rviz.publisherUpdate('/master', topic, current)
            if count == 2:
                resent.append(topic)
        if resent:
            say('漏接，正在補連：' + '、'.join(resent))
        if failed:
            say('補連 {} 次仍失敗，請關掉 RViz 重開：{}'.format(MAX_TRIES, '、'.join(failed)))

    def run(self):
        while True:
            try:
                return self.process.wait(PERIOD)   # window closed: leave with RViz's code
            except subprocess.TimeoutExpired:
                pass
            try:
                self.check()
            except (OSError, http.client.HTTPException, xmlrpc.client.Error, RuntimeError):
                pass   # no answer (Wi-Fi, stack restarting): try again next time


def main():
    if len(sys.argv) < 2:
        sys.exit('usage: rviz_guard.py <rviz command...>')
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(143))
    guard = Guard(sys.argv[1:], os.environ.get('ROS_MASTER_URI', 'http://localhost:11311'))
    try:
        return guard.run()
    except KeyboardInterrupt:
        return 130
    finally:
        guard.stop()


if __name__ == '__main__':
    sys.exit(main())
