"""launch_testing of the real safety_gate_node with a MOCK monitor and fake producers.

Isolated graph (localhost only, random domain). No robot, no Gazebo, no MoveIt.
Covers: continuous zeros while locked, the publisher set on the final topics, arming, clamps,
quiet producer, dead producer, dead monitor,
an intruder publisher on a final topic and the latency of the gate.
The dead gate / graceful shutdown cases are in test_gate_death_launch.py (launch_testing stops the
whole run when a process under test is killed).
"""
import os
import signal
import statistics
import subprocess
import sys
import time
import unittest

import launch
import launch_testing
import launch_testing.actions
import launch_testing.asserts
from ament_index_python.packages import get_package_prefix
from launch_ros.actions import Node

sys.path.insert(0, os.path.dirname(__file__))
from gate_test_utils import (Probe, Spinner, TWIST_IN, TWIST_OUT, JOINT_OUT, is_zero,  # noqa: E402
                             percentile)

import rclpy  # noqa: E402
from geometry_msgs.msg import TwistStamped  # noqa: E402
from std_srvs.srv import Trigger  # noqa: E402

PRODUCER = """
import time, rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
from std_msgs.msg import Float64MultiArray
rclpy.init()
n = Node('fake_producer')
tp = n.create_publisher(TwistStamped, '/helene/cmd_twist_raw', 10)
jp = n.create_publisher(Float64MultiArray, '/helene/cmd_joint_raw', 10)
while rclpy.ok():
    t = TwistStamped(); t.header.stamp = n.get_clock().now().to_msg(); t.header.frame_id = 'base_link'
    t.twist.linear.x = 0.3; t.twist.linear.y = 0.4        # |lin| = 0.5 m/s: the gate must clamp to 0.1
    tp.publish(t)
    jp.publish(Float64MultiArray(data=[2.0, -1.0, 0.0, 0.0, 0.0, 0.5]))   # must clamp to 0.5 max
    time.sleep(0.01)
"""

_ACTIONS = {}


def generate_test_description():
    gate = Node(package='controller_helene', executable='safety_gate_node', name='safety_gate',
                output='screen')
    monitor = Node(package='controller_helene', executable='mock_safety_monitor',
                   name='mock_safety_monitor', output='screen')
    producer = launch.actions.ExecuteProcess(cmd=[sys.executable, '-c', PRODUCER], output='screen')
    _ACTIONS.update(gate=gate, monitor=monitor, producer=producer)
    return launch.LaunchDescription([gate, monitor, producer,
                                     launch_testing.actions.ReadyToTest()]), _ACTIONS


def pid_of(action):
    return action.process_details['pid']


def mock_monitor_path():
    return os.path.join(get_package_prefix('controller_helene'), 'lib', 'controller_helene',
                        'mock_safety_monitor')


def gate_path():
    return os.path.join(get_package_prefix('controller_helene'), 'lib', 'controller_helene',
                        'safety_gate_node')


class TestGate(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.probe = Probe()
        cls.spin = Spinner(cls.probe)
        cls.cli = cls.probe.create_client(Trigger, '/safety_gate/rearm')
        cls.lock_cli = cls.probe.create_client(Trigger, '/safety_gate/lock')
        assert cls.cli.wait_for_service(timeout_sec=20.0), 'safety_gate not up'
        cls.spawned = []

    @classmethod
    def tearDownClass(cls):
        cls.probe.stop_producer()
        for p in cls.spawned:
            if p.poll() is None:
                p.kill()
        cls.spin.stop()
        cls.probe.destroy_node()
        rclpy.shutdown()

    def call(self, client):
        fut = client.call_async(Trigger.Request())
        self.assertTrue(self.probe.wait_until(fut.done, 5.0), 'service timeout')
        return fut.result()

    def rearm(self, timeout=10.0):
        end = time.monotonic() + timeout
        r = None
        while time.monotonic() < end:
            r = self.call(self.cli)
            if r.success:
                return r
            time.sleep(0.25)
        self.fail('rearm refused: %s' % (r.message if r else '?'))

    # ------------------------------------------------------------------------------------------
    def test_01_locked_publishes_zero_continuously_while_producers_push(self):
        # the external producer is already publishing a large command; the gate is LOCKED
        t0 = self.probe.mark()
        time.sleep(1.0)
        tw = self.probe.twist_since(t0)
        jt = self.probe.joint_since(t0)
        self.assertGreater(len(tw), 80, 'not a continuous stream (~100 Hz expected): %d' % len(tw))
        self.assertGreater(len(jt), 80)
        self.assertTrue(all(is_zero(v) for _, v in tw), 'non zero twist leaked through a locked gate')
        self.assertTrue(all(is_zero(v) for _, v in jt), 'non zero joint command leaked')

    def test_02_only_the_gate_publishes_the_final_topics(self):
        for topic in (TWIST_OUT, JOINT_OUT):
            names = sorted(e.node_name for e in self.probe.get_publishers_info_by_topic(topic))
            self.assertEqual(names, ['safety_gate'], '%s: %s' % (topic, names))

    def test_03_rearm_then_clamped_commands_pass(self):
        r = self.rearm()
        self.assertTrue(r.success, r.message)
        t0 = self.probe.mark()
        self.assertTrue(self.probe.wait_until(
            lambda: any(not is_zero(v) for _, v in self.probe.twist_since(t0)), 3.0))
        time.sleep(0.3)
        tw = [v for _, v in self.probe.twist_since(t0 + 0.2)]
        jt = [v for _, v in self.probe.joint_since(t0 + 0.2)]
        v = tw[-1]
        self.assertAlmostEqual((v[0] ** 2 + v[1] ** 2 + v[2] ** 2) ** 0.5, 0.10, places=6)
        self.assertAlmostEqual(v[1] / v[0], 4.0 / 3.0, places=6)
        j = jt[-1]
        self.assertAlmostEqual(j[0], 0.5, places=9)
        self.assertAlmostEqual(j[1], -0.25, places=9)
        self.assertAlmostEqual(j[5], 0.125, places=9)

    def test_04_dead_producer_gives_zero_within_the_timeout(self):
        os.kill(pid_of(_ACTIONS['producer']), signal.SIGKILL)
        t_kill = time.monotonic()
        ok = self.probe.wait_until(lambda: len(self.probe.twist_since(t_kill)) > 0 and
                                   is_zero(self.probe.twist_since(t_kill)[-1][1]) and
                                   is_zero(self.probe.joint_since(t_kill)[-1][1]), 2.0)
        self.assertTrue(ok)
        first_zero = next(t for t, v in self.probe.twist_since(t_kill) if is_zero(v))
        dt = first_zero - t_kill
        print('LATENCY producer death -> zero twist: %.0f ms' % (1e3 * dt))
        self.assertLess(dt, 0.25)
        time.sleep(0.3)
        tail = self.probe.twist_since(time.monotonic() - 0.2)
        self.assertGreater(len(tail), 10, 'the gate must keep publishing zeros, not go silent')
        self.assertTrue(all(is_zero(v) for _, v in tail))

    def test_05_latency_added_by_the_gate(self):
        # in-process producer: stamp the send time in the message, compare with the receive time
        sent = {}
        lat = []
        probe = self.probe

        def on_out(m):
            k = int(round(m.twist.linear.x * 1e6))
            if k in sent:
                lat.append(time.monotonic() - sent.pop(k))

        sub = probe.create_subscription(TwistStamped, TWIST_OUT, on_out, 100)
        # baseline: the same hop without the gate (publish and receive on an unrelated topic)
        base = []
        bsent = {}

        def on_base(m):
            k = int(round(m.twist.linear.x * 1e6))
            if k in bsent:
                base.append(time.monotonic() - bsent.pop(k))

        bsub = probe.create_subscription(TwistStamped, '/helene/latency_baseline', on_base, 100)
        bpub = probe.create_publisher(TwistStamped, '/helene/latency_baseline', 10)
        time.sleep(1.0)
        n = 600
        for k in range(1, n + 1):
            m = TwistStamped()
            m.header.frame_id = 'base_link'
            m.twist.linear.x = k * 1e-6          # at most 6e-4 m/s: far below any clamp
            sent[k] = time.monotonic()
            probe.twist_pub.publish(m)
            bsent[k] = time.monotonic()
            bpub.publish(m)
            time.sleep(0.01)
        time.sleep(0.5)
        probe.destroy_subscription(sub)
        probe.destroy_subscription(bsub)
        self.assertGreater(len(lat), 0.8 * n, 'gate forwarded %d/%d' % (len(lat), n))
        ms = [1e3 * x for x in lat]
        bms = [1e3 * x for x in base]
        print('LATENCY gate (producer publish -> gated topic): n=%d p50=%.2f p95=%.2f p99=%.2f max=%.2f ms'
              % (len(ms), statistics.median(ms), percentile(ms, 0.95), percentile(ms, 0.99), max(ms)))
        print('LATENCY baseline (one DDS hop, no gate):       n=%d p50=%.2f p95=%.2f p99=%.2f max=%.2f ms'
              % (len(bms), statistics.median(bms), percentile(bms, 0.95), percentile(bms, 0.99), max(bms)))
        self.assertLess(percentile(ms, 0.99), 30.0)

    def test_06_dead_monitor_locks_within_the_heartbeat_timeout_and_stays_locked(self):
        self.probe.start_producer(twist=(0.05, 0, 0, 0, 0, 0), joint=(0.2, 0, 0, 0, 0, 0))
        t0 = self.probe.mark()
        self.assertTrue(self.probe.wait_until(
            lambda: any(not is_zero(v) for _, v in self.probe.twist_since(t0)), 3.0), 'not forwarding')
        os.kill(pid_of(_ACTIONS['monitor']), signal.SIGKILL)
        t_kill = time.monotonic()
        self.assertTrue(self.probe.wait_until(lambda: any(is_zero(v) for _, v in self.probe.twist_since(t_kill)), 2.0))
        first_zero_t = next(t for t, v in self.probe.twist_since(t_kill) if is_zero(v))
        first_zero_j = next(t for t, v in self.probe.joint_since(t_kill) if is_zero(v))
        print('LATENCY monitor death -> zero: twist %.0f ms, joint %.0f ms'
              % (1e3 * (first_zero_t - t_kill), 1e3 * (first_zero_j - t_kill)))
        self.assertLess(first_zero_t - t_kill, 0.25)
        self.assertLess(first_zero_j - t_kill, 0.25)
        time.sleep(1.0)
        tail = self.probe.twist_since(first_zero_t)
        self.assertTrue(all(is_zero(v) for _, v in tail), 'a zero was followed by motion')
        # the producer is still pushing: without a heartbeat the gate must not re-open
        # (and a rearm without a monitor must be refused)
        self.assertFalse(self.call(self.cli).success)

    def test_07_a_new_monitor_does_not_reopen_the_gate_by_itself(self):
        p = subprocess.Popen([mock_monitor_path()], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        self.spawned.append(p)
        time.sleep(3.0)    # OK for more than rearm_ok_time
        t0 = self.probe.mark()
        time.sleep(0.5)
        self.assertTrue(all(is_zero(v) for _, v in self.probe.twist_since(t0)), 'latched gate re-opened')
        self.rearm()
        t1 = self.probe.mark()
        self.assertTrue(self.probe.wait_until(
            lambda: any(not is_zero(v) for _, v in self.probe.twist_since(t1)), 3.0))
        self.new_monitor = p

    def test_08_monitor_trip_locks_at_once(self):
        trip = self.probe.create_client(Trigger, '/mock_safety_monitor/trip')
        self.assertTrue(trip.wait_for_service(timeout_sec=5.0))
        t0 = self.probe.mark()
        self.assertTrue(self.probe.wait_until(
            lambda: any(not is_zero(v) for _, v in self.probe.twist_since(t0)), 3.0))
        t_trip = time.monotonic()
        self.call(trip)
        self.assertTrue(self.probe.wait_until(lambda: any(is_zero(v) for _, v in self.probe.twist_since(t_trip)), 2.0))
        dt = next(t for t, v in self.probe.twist_since(t_trip) if is_zero(v)) - t_trip
        print('LATENCY monitor TRIP -> zero: %.0f ms' % (1e3 * dt))
        self.assertLess(dt, 0.15)
        clear = self.probe.create_client(Trigger, '/mock_safety_monitor/clear')
        self.assertTrue(clear.wait_for_service(timeout_sec=5.0))
        self.call(clear)
        time.sleep(0.5)
        self.assertTrue(all(is_zero(v) for _, v in self.probe.twist_since(time.monotonic() - 0.4)),
                        'cleared monitor re-opened the gate without a rearm')
        time.sleep(2.0)
        self.rearm()

    def test_09_an_intruder_on_a_final_topic_locks_the_gate(self):
        t0 = self.probe.mark()
        self.assertTrue(self.probe.wait_until(
            lambda: any(not is_zero(v) for _, v in self.probe.twist_since(t0)), 3.0), 'gate not forwarding')
        intruder = self.probe.create_publisher(TwistStamped, TWIST_OUT, 10)   # a bypass publisher
        t_in = time.monotonic()
        self.assertTrue(self.probe.wait_until(
            lambda: len(self.probe.twist_since(t_in + 0.05)) > 5 and
            is_zero(self.probe.twist_since(t_in)[-1][1]), 3.0), 'gate did not lock on the intruder')
        dt = next(t for t, v in self.probe.twist_since(t_in) if is_zero(v)) - t_in
        print('LATENCY intruder publisher -> gate locked (discovery + guard period 0.5 s): %.0f ms' % (1e3 * dt))
        self.probe.destroy_publisher(intruder)
        time.sleep(1.0)
        # still locked after the intruder is gone: needs an explicit rearm
        self.assertTrue(all(is_zero(v) for _, v in self.probe.twist_since(time.monotonic() - 0.5)))
        self.rearm()


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    def test_exit_codes(self, proc_info):
        # the processes killed on purpose are allowed to exit with a signal
        launch_testing.asserts.assertExitCodes(proc_info, allowable_exit_codes=[0, -2, -6, -9, -15, 1])
