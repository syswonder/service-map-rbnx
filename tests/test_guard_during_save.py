"""Replay synthetic intermediate poses while the real checkpoint worker is blocked."""
import math
import tempfile
import threading
import time
import unittest
from collections import deque
from types import SimpleNamespace as NS
from unittest.mock import patch

from mapping_rbnx.slam_checkpoints import MappingSession
from mapping_rbnx.slam_guard import PoseJumpGuard, RuntimeGuard
from test_slam_checkpoints import fake_capture, fake_inspect


def message(stamp, pose):
    x, y, yaw = pose
    sec, ns = divmod(stamp, 10**9)
    return NS(header=NS(stamp=NS(sec=sec, nanosec=ns)), pose=NS(pose=NS(
        position=NS(x=x, y=y), orientation=NS(w=math.cos(yaw/2), z=math.sin(yaw/2), x=0., y=0.))))


class GuardDuringSave(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.entered = threading.Event()
        self.release = threading.Event()

        def capture(directory):
            self.entered.set()
            if not self.release.wait(5):
                raise TimeoutError
            fake_capture(directory)

        inspect = patch('mapping_rbnx.slam_checkpoints.inspect_graph', side_effect=fake_inspect)
        inspect.start()
        self.addCleanup(inspect.stop)
        self.session = MappingSession(tmp.name, capture, threading.RLock())
        self.addCleanup(self.session.close)
        self.addCleanup(self.release.set)
        # Substitute the ROS transport only. Use actual worker, callbacks and guard.
        self.odom = {}
        g = self.session.guard = self.g = RuntimeGuard.__new__(RuntimeGuard)
        g.session = self.session
        g.session_id = None
        g.pending = deque()
        g._lookup = self.odom.get
        self.session.begin()
        self.session.request()
        self.assertTrue(self.entered.wait(2))

    def finish(self, expected):
        self.release.set()
        deadline = time.monotonic()+3
        while time.monotonic() < deadline and self.session.status()['state'] == 'saving':
            time.sleep(.01)
        self.assertEqual(self.session.status()['state'], expected)

    def test_gradual_correction(self):
        # Rounded incident endpoints. Original intermediate samples were not recorded.
        cases = [
            (114, (-53.240,-5.616,-1.295), (-52.068,-11.681,-1.284),
             (-47.744,-2.705,-1.448), (-47.042,-8.357,-1.453)),
            (105, (-53.192,-3.508,-1.355), (-52.607,-8.124,-1.347),
             (-10.024,.479,-.020), (-5.834,.236,-.061))]
        for n, a, b, c, d in cases:
            old = PoseJumpGuard()
            old.update(0, a, c)
            self.assertIn('review', old.update(n, b, d))
            # Translate the second trajectory in time and start a fresh monitor.
            self.g.session_id = None
            for i in range(n+1):
                stamp = (1+i)*100_000_000
                self.odom[stamp] = tuple(x+(y-x)*i/n for x,y in zip(c,d))
                self.g.observe(message(stamp, tuple(x+(y-x)*i/n for x,y in zip(a,b))))
                self.assertEqual(self.g.guard.previous[0], stamp)
                self.assertIsNone(self.g.pose_fault)
        self.finish('mapping')
        self.assertIsNotNone(self.session.status()['last_checkpoint'])

    def test_transient_jump_survives_recovery_and_blocks_commit(self):
        for stamp, x in enumerate([0., .7, 0.], 1):
            self.odom[stamp] = (0., 0., 0.)
            self.g.observe(message(stamp, (x, 0., 0.)))
        self.assertIn('review', self.g.pose_fault)
        self.finish('suspect')
        self.assertEqual(self.session.store.list(), [])
        self.session.begin()
        self.assertIsNone(self.g())

    def test_delayed_tf_preserves_order_and_intermediate_jump(self):
        for i in (1, 3):
            self.odom[i] = (0., 0., 0.)
        for i in (1, 2, 3):
            self.g.observe(message(i, (.75 if i == 2 else 0., 0., 0.)))
        self.assertEqual(len(self.g.pending), 2)
        self.odom[2] = (0., 0., 0.)
        self.g.retry_pending()
        self.assertIn('review', self.g.pose_fault)
        self.finish('suspect')

    def _wait_at_commit(self, displacement):
        self.odom[1] = (0., 0., 0.)
        self.g.observe(message(1, (0., 0., 0.)))
        self.g.observe(message(2, (displacement, 0., 0.)))
        waiting = threading.Event()
        def lookup(stamp):
            if stamp == 2:
                waiting.set()
            return self.odom.get(stamp)
        self.g._lookup = lookup
        self.release.set()
        self.assertTrue(waiting.wait(2))
        self.assertEqual(self.session.store.list(), [])

    def test_commit_waits_for_delayed_tf_and_rejects_jump(self):
        self._wait_at_commit(.8)
        self.odom[2] = (0., 0., 0.)
        self.g.retry_pending()
        self.finish("suspect")
        self.assertEqual(self.session.store.list(), [])

    def test_commit_accepts_valid_delayed_tf(self):
        self._wait_at_commit(.8)
        self.odom[2] = (.8, 0., 0.)
        self.g.retry_pending()
        self.finish("mapping")
        self.assertEqual(len(self.session.store.list()), 1)

    def test_tf_timeout_rejects_only_save_and_preserves_latest(self):
        self.finish("mapping")
        latest = self.session.store.root / self.session.status()["session_id"] / "latest.json"
        before = latest.read_bytes()
        self.g.observe(message(2, (.8, 0., 0.)))
        self.assertTrue(self.session.request()["ok"])
        deadline = time.monotonic() + 3
        while not self.session.status()["error"] and time.monotonic() < deadline:
            time.sleep(.01)
        self.assertIn("odom TF", self.session.status()["error"])
        self.assertEqual(self.session.status()["state"], "mapping")
        self.assertEqual(latest.read_bytes(), before)
        self.assertEqual(len(self.session.store.list()), 1)
        with self.assertRaisesRegex(RuntimeError, "odom TF"):
            self.session.check_health()
        self.odom[3] = (0., 0., 0.)
        self.g.observe(message(3, (0., 0., 0.)))
        self.session.check_health()

    def test_tf_timeout_does_not_reset_anchor(self):
        self.odom[1] = self.odom[4_000_000_000] = (0., 0., 0.)
        self.g.observe(message(1, (0., 0., 0.)))
        with patch('mapping_rbnx.slam_guard.time.monotonic', return_value=0):
            self.g.observe(message(2, (0., 0., 0.)))
        self.g.observe(message(4_000_000_000, (1., 0., 0.)))
        self.finish('suspect')
