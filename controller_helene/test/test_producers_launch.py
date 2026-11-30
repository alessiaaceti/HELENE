"""launch_testing: the real producer nodes of the repo against the real safety gate (mock monitor).

Isolated graph (localhost, random domain), no robot, no Gazebo. A fake force sensor feeds
helene_force_servo_teleop and helene_joystick_teleop; we then look at who publishes on the final
topics and at what reaches them with the gate LOCKED and ARMED.
"""
import os
import sys
import time
import unittest

import launch
import launch_testing
import launch_testing.actions
import launch_testing.asserts
from launch_ros.actions import Node

sys.path.insert(0, os.path.dirname(__file__))
from gate_test_utils import Probe, Spinner, TWIST_IN, JOINT_IN, TWIST_OUT, JOINT_OUT, is_zero  # noqa: E402

import rclpy  # noqa: E402
from geometry_msgs.msg import WrenchStamped  # noqa: E402
from std_srvs.srv import Trigger  # noqa: E402


def generate_test_description():
    nodes = [
        Node(package='controller_helene', executable='safety_gate_node', name='safety_gate', output='screen'),
        Node(package='controller_helene', executable='mock_safety_monitor', name='mock_safety_monitor',
             output='screen'),
        Node(package='tf2_ros', executable='static_transform_publisher', name='tf_axis6',
             arguments=['--frame-id', 'base_link', '--child-frame-id', 'axis_6']),
        Node(package='controller_helene', executable='helene_force_servo_teleop',
             name='helene_force_servo_teleop', output='screen',
             parameters=[{'sensor_frame': 'axis_6', 'command_frame': 'base_link'}]),
        Node(package='controller_helene', executable='helene_joystick_teleop', output='screen',
             parameters=[{'force_deadband': 0.5, 'force_to_velocity_scale': 0.01}]),
        Node(package='controller_helene', executable='force_feedback_node', output='screen'),
        Node(package='controller_helene', executable='screw_insertion_node', output='screen',
             parameters=[{'auto_start': False}]),
    ]
    return launch.LaunchDescription(nodes + [launch_testing.actions.ReadyToTest()])


class TestProducers(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.probe = Probe('producers_probe')
        cls.spin = Spinner(cls.probe)
        cls.wrench_pub = cls.probe.create_publisher(WrenchStamped, '/force_torque_sensor', 10)
        cls.wrench2_pub = cls.probe.create_publisher(WrenchStamped, '/helene/force_sensor', 10)
        cls.cli = cls.probe.create_client(Trigger, '/safety_gate/rearm')
        assert cls.cli.wait_for_service(timeout_sec=20.0)
        cls.probe.twist_in_log = []
        from geometry_msgs.msg import TwistStamped
        cls.probe.create_subscription(
            TwistStamped, TWIST_IN, lambda m: cls.probe.twist_in_log.append(
                (time.monotonic(), m.twist.linear.x, m.twist.linear.y, m.twist.linear.z)), 100)

    @classmethod
    def tearDownClass(cls):
        cls.spin.stop()
        cls.probe.destroy_node()
        rclpy.shutdown()

    def names(self, topic):
        return sorted(e.node_name for e in self.probe.get_publishers_info_by_topic(topic))

    def feed(self, fx, secs):
        end = time.monotonic() + secs
        while time.monotonic() < end:
            for pub in (self.wrench_pub, self.wrench2_pub):
                m = WrenchStamped()
                m.header.frame_id = 'axis_6'
                m.wrench.force.x = fx
                pub.publish(m)
            time.sleep(0.01)

    def test_01_final_topics_have_one_publisher_the_gate(self):
        time.sleep(2.0)
        self.assertEqual(self.names(TWIST_OUT), ['safety_gate'])
        self.assertEqual(self.names(JOINT_OUT), ['safety_gate'])
        twist_in = self.names(TWIST_IN)
        joint_in = self.names(JOINT_IN)
        print('PUBLISHERS %s: %s' % (TWIST_IN, twist_in))
        print('PUBLISHERS %s: %s' % (JOINT_IN, joint_in))
        for n in ('helene_force_servo_teleop', 'helene_force_teleop', 'screw_insertion_node'):
            self.assertIn(n, twist_in)
        self.assertIn('force_feedback_node', joint_in)

    def test_02_teleop_and_joystick_reach_the_final_topic_only_through_the_gate(self):
        # tare of the teleop: 100 samples at 0 N, then a 3 N push
        self.feed(0.0, 2.5)
        t0 = self.probe.mark()
        self.feed(3.0, 1.5)
        raw = [r for r in self.probe.twist_in_log if r[0] >= t0]
        self.assertTrue(any(abs(r[1]) > 1e-4 or abs(r[2]) > 1e-4 for r in raw),
                        'the producers did not command anything (test setup)')
        final = self.probe.twist_since(t0)
        self.assertGreater(len(final), 100)
        self.assertTrue(all(is_zero(v) for _, v in final), 'motion reached the final topic through a LOCKED gate')

    def test_03_armed_gate_forwards_teleop(self):
        end = time.monotonic() + 10
        ok = False
        while time.monotonic() < end and not ok:
            fut = self.cli.call_async(Trigger.Request())
            self.probe.wait_until(fut.done, 3.0)
            ok = bool(fut.result() and fut.result().success)
            time.sleep(0.3)
        self.assertTrue(ok, 'rearm refused')
        t0 = self.probe.mark()
        self.feed(3.0, 1.5)
        final = self.probe.twist_since(t0 + 0.5)
        self.assertTrue(any(not is_zero(v) for _, v in final), 'armed gate forwarded nothing')
        mx = max(max(abs(x) for x in v[:3]) for _, v in final)
        self.assertLessEqual(mx, 0.10 + 1e-9)
        # the force stops: producers go back to ~0 and so does the output (no latch needed)
        self.feed(0.0, 3.0)
        tail = self.probe.twist_since(time.monotonic() - 0.3)
        self.assertTrue(all(abs(v[0]) < 0.003 for _, v in tail), 'did not decay: %s' % (tail[-1],))


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    def test_exit_codes(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info, allowable_exit_codes=[0, -2, -6, -15, 1])
