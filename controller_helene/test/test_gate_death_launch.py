"""launch_testing: death of the gate itself, with a MOCK monitor and a fake producer.

Isolated graph (localhost only, random domain). No robot, no Gazebo, no MoveIt.
1. a gate that is terminated (SIGTERM) leaves a ZERO behind even if the producer keeps pushing;
2. a gate that is killed (SIGKILL) leaves SILENCE: nothing publishes zero any more. This is the
   limit of any PC-side gate and is what F2 (firmware / hardware interface watchdog) must cover.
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


class TestAGracefulShutdown(unittest.TestCase):
    """A second gate on private topics, SIGTERM while armed and while the producer keeps pushing."""

    def test_zeros_are_left_behind_on_sigterm(self):
        if not rclpy.ok():
            rclpy.init()
        out_t, out_j = '/t2/twist_out', '/t2/joint_out'
        probe = Probe('gate_probe2', twist_out=out_t, joint_out=out_j)
        spin = Spinner(probe)
        gate = subprocess.Popen([gate_path(), '--ros-args', '-r', '__node:=safety_gate_2',
                                 '-p', 'twist_out_topic:=' + out_t, '-p', 'joint_out_topic:=' + out_j,
                                 '-p', 'guard_period:=0.0', '-p', 'heartbeat_topic:=/t2/ok',
                                 '-p', 'twist_in_topic:=/t2/in_twist', '-p', 'joint_in_topic:=/t2/in_joint'],
                                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        mon = subprocess.Popen([mock_monitor_path(), '--ros-args', '-r', '__node:=mock2',
                                '-p', 'heartbeat_topic:=/t2/ok'], stdout=subprocess.DEVNULL,
                               stderr=subprocess.DEVNULL)
        try:
            from std_msgs.msg import Float64MultiArray
            jp = probe.create_publisher(Float64MultiArray, '/t2/in_joint', 10)
            cli = probe.create_client(Trigger, '/safety_gate_2/rearm')
            self.assertTrue(cli.wait_for_service(timeout_sec=20.0))
            end = time.monotonic() + 15
            armed = False
            while time.monotonic() < end and not armed:
                fut = cli.call_async(Trigger.Request())
                probe.wait_until(fut.done, 3.0)
                armed = bool(fut.result() and fut.result().success)
                time.sleep(0.3)
            self.assertTrue(armed)
            stop = [False]

            import threading

            def push():
                while not stop[0]:
                    jp.publish(Float64MultiArray(data=[0.3, 0, 0, 0, 0, 0]))
                    time.sleep(0.01)

            th = threading.Thread(target=push, daemon=True)
            th.start()
            t0 = time.monotonic()
            self.assertTrue(probe.wait_until(lambda: any(not is_zero(v) for _, v in probe.joint_since(t0)), 3.0))
            gate.send_signal(signal.SIGTERM)       # the producer keeps pushing 0.3 rad/s
            gate.wait(timeout=10)
            time.sleep(0.3)
            stop[0] = True
            th.join(1.0)
            last = probe.joint_since(0)[-1][1]
            self.assertTrue(is_zero(last), 'last command left by a terminated gate: %s' % (last,))
        finally:
            for p in (gate, mon):
                if p.poll() is None:
                    p.kill()
            spin.stop()
            probe.destroy_node()
            rclpy.try_shutdown()


class TestBDeadGate(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.probe = Probe('gate_probe')
        cls.spin = Spinner(cls.probe)
        cls.cli = cls.probe.create_client(Trigger, '/safety_gate/rearm')
        assert cls.cli.wait_for_service(timeout_sec=20.0)

    @classmethod
    def tearDownClass(cls):
        cls.spin.stop()
        cls.probe.destroy_node()
        rclpy.shutdown()

    def test_gate_sigkill_leaves_silence_not_zero(self):
        """DOCUMENTS A LIMIT: a crashed gate (SIGKILL) cannot publish zeros. The velocity controller
        keeps the last value it received. Only F2 (firmware / hardware interface watchdog) covers it."""
        end = time.monotonic() + 15
        armed = False
        while time.monotonic() < end and not armed:
            fut = self.cli.call_async(Trigger.Request())
            self.probe.wait_until(fut.done, 3.0)
            armed = bool(fut.result() and fut.result().success)
            time.sleep(0.3)
        self.assertTrue(armed)
        t0 = self.probe.mark()
        self.assertTrue(self.probe.wait_until(
            lambda: any(not is_zero(v) for _, v in self.probe.joint_since(t0)), 3.0))
        os.kill(pid_of(_ACTIONS['gate']), signal.SIGKILL)
        t_kill = time.monotonic()
        time.sleep(1.0)
        after = self.probe.joint_since(t_kill + 0.2)
        print('INFO after SIGKILL of the gate: %d messages in the following 0.8 s (0 = silence)' % len(after))
        self.assertEqual(len(after), 0)
        last = self.probe.joint_since(t_kill - 0.2)[-1][1] if self.probe.joint_since(t_kill - 0.2) else None
        print('INFO last joint command before the kill: %s' % (last,))



@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    def test_exit_codes(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info, allowable_exit_codes=[0, -2, -6, -9, -15, 1])
