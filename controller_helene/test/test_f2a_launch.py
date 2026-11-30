"""launch_testing of F2a: what the hardware interface sends to the firmware when the gate or
ros2_control_node die. OFFLINE: the real HeleneHardwareInterface runs inside the real
ros2_control_node, fed by a FAKE ESP32 telemetry publisher (/esp_joint_states). No micro-ROS
agent, no serial port, no firmware, no robot. Isolated graph (localhost, random domain).

The observable is /helene_trajectory_controller/joint_commands: it is exactly what the micro-ROS
agent forwards to the firmware, and every message on it renews the firmware watchdog (300 ms).

GATE_ALIVE_TIMEOUT=0.15 (default): F2a on. GATE_ALIVE_TIMEOUT=0: NEGATIVE CONTROL, F2a off; the same
kill must then leave a held, renewed, non zero command: proof that the test can see the hazard.
"""
import os
import signal
import subprocess
import sys
import threading
import time
import unittest

import launch
import launch_testing
import launch_testing.actions
import launch_testing.asserts
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch.actions import ExecuteProcess, TimerAction
from launch_ros.actions import Node

sys.path.insert(0, os.path.dirname(__file__))
from gate_test_utils import Probe, Spinner, is_zero  # noqa: E402  (sets the isolated ROS env)

import rclpy  # noqa: E402
from rclpy.node import Node as RclNode  # noqa: E402
from sensor_msgs.msg import JointState  # noqa: E402
from std_srvs.srv import Trigger  # noqa: E402

TIMEOUT = float(os.environ.get('GATE_ALIVE_TIMEOUT', '0.15'))
F2A_ON = TIMEOUT > 0.0
CMD_TOPIC = '/helene_trajectory_controller/joint_commands'
_ACTIONS = {}

FAKE_ESP = """
import time, rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
rclpy.init(); n = Node('fake_esp')
p = n.create_publisher(JointState, 'esp_joint_states', 10)
while rclpy.ok():
    m = JointState(); m.header.stamp = n.get_clock().now().to_msg()
    m.name = ['q1','q2','q3','q4','q5','q6']; m.position = [0.0]*6; m.velocity = [0.0]*6
    p.publish(m); time.sleep(0.02)
"""


def lib(name):
    return os.path.join(get_package_prefix('controller_helene'), 'lib', 'controller_helene', name)


def generate_test_description():
    xacro = os.path.join(get_package_share_directory('hw_description'), 'urdf', 'helene_hw.urdf.xacro')
    urdf = subprocess.check_output(['xacro', xacro, 'use_mock_hardware:=false',
                                    'gate_alive_timeout:=%s' % TIMEOUT]).decode()
    controllers = os.path.join(get_package_share_directory('controller_helene'), 'config',
                               'helene_controllers.yaml')
    esp = ExecuteProcess(cmd=[sys.executable, '-c', FAKE_ESP], output='screen')
    ros2_control = Node(package='controller_manager', executable='ros2_control_node', output='screen',
                        parameters=[{'robot_description': urdf}, controllers])
    monitor = Node(package='controller_helene', executable='mock_safety_monitor',
                   name='mock_safety_monitor', output='screen')
    spawn_jsb = Node(package='controller_manager', executable='spawner', arguments=['joint_state_broadcaster'])
    spawn_vel = Node(package='controller_manager', executable='spawner',
                     arguments=['helene_velocity_controller'])
    _ACTIONS.update(esp=esp, ros2_control=ros2_control, monitor=monitor)
    return launch.LaunchDescription([
        esp, ros2_control, monitor,
        TimerAction(period=4.0, actions=[spawn_jsb]),
        TimerAction(period=6.0, actions=[spawn_vel]),
        launch_testing.actions.ReadyToTest()]), _ACTIONS


class CmdProbe(Probe):
    """Records what is sent towards the firmware."""

    def __init__(self):
        super().__init__('f2a_probe')
        self.cmd = []   # (t, velocity tuple)
        self.create_subscription(JointState, CMD_TOPIC, self._on_cmd, 200)

    def _on_cmd(self, m):
        with self.lock:
            self.cmd.append((time.monotonic(), tuple(m.velocity)))

    def cmd_since(self, t0):
        with self.lock:
            return [(t, v) for t, v in self.cmd if t >= t0]


class TestF2a(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.probe = CmdProbe()
        cls.spin = Spinner(cls.probe)
        cls.gate = None
        cls.cli = cls.probe.create_client(Trigger, '/safety_gate/rearm')

    @classmethod
    def tearDownClass(cls):
        cls.probe.stop_producer()
        if cls.gate and cls.gate.poll() is None:
            cls.gate.kill()
        cls.spin.stop()
        cls.probe.destroy_node()
        rclpy.shutdown()

    def start_gate(self):
        type(self).gate = subprocess.Popen([lib('safety_gate_node')], stdout=subprocess.DEVNULL,
                                           stderr=subprocess.DEVNULL)

    def rearm(self, timeout=20.0):
        self.assertTrue(self.cli.wait_for_service(timeout_sec=20.0))
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            fut = self.cli.call_async(Trigger.Request())
            self.probe.wait_until(fut.done, 3.0)
            if fut.result() and fut.result().success:
                return
            time.sleep(0.3)
        self.fail('rearm refused')

    def nonzero_after(self, t0):
        return [(t, v) for t, v in self.probe.cmd_since(t0) if not is_zero(v)]

    # ----------------------------------------------------------------------------------
    def test_01_command_reaches_the_firmware_path_only_with_a_live_gate(self):
        # no gate yet: the hardware interface must not send anything at all (F2a only)
        if F2A_ON:
            time.sleep(8.0)   # the velocity controller is spawned at 6 s
            self.assertEqual(self.probe.cmd_since(time.monotonic() - 2.0), [],
                             'commands sent to the firmware path with no gate ever seen')
        self.start_gate()
        self.rearm()
        self.probe.start_producer(joint=(0.2, 0, 0, 0, 0, 0), hz=100.0)
        t0 = time.monotonic()
        ok = self.probe.wait_until(lambda: len(self.nonzero_after(t0)) > 20, 20.0)
        self.assertTrue(ok, 'the command did not reach joint_commands (velocity controller not active?)')
        v = self.nonzero_after(t0)[-1][1]
        self.assertAlmostEqual(v[0], 0.2, places=6)

    def test_02_gate_sigkill_f2a(self):
        t_kill = time.monotonic()
        self.gate.send_signal(signal.SIGKILL)
        self.gate.wait(5)
        self.probe.stop_producer()      # the producer outlives the gate in reality; irrelevant here
        time.sleep(2.0)
        msgs = self.probe.cmd_since(t_kill)
        nz = [t - t_kill for t, v in msgs if not is_zero(v)]
        last = max((t - t_kill for t, _ in msgs), default=0.0)
        print('F2A gate SIGKILL: messages after kill=%d, last nonzero at +%.0f ms, last message at +%.0f ms'
              % (len(msgs), 1e3 * (max(nz) if nz else 0), 1e3 * last))
        if F2A_ON:
            self.assertLess(max(nz) if nz else 0.0, 0.25, 'a non zero command was renewed too long')
            self.assertLess(last, 0.35, 'stream not silent: the firmware watchdog keeps being fed')
            silence = self.probe.cmd_since(t_kill + 0.4)
            self.assertEqual(silence, [], 'messages still sent %d ms after the gate died' % 400)
        else:
            # negative control: without F2a the held command keeps being renewed
            self.assertGreater(len(nz), 100)
            self.assertGreater(max(nz), 1.5)
            print('F2A NEGATIVE CONTROL: stale command renewed for at least %.1f s after the gate died' % max(nz))

    def test_03_a_new_gate_does_not_inherit_the_stale_command(self):
        if not F2A_ON:
            self.skipTest('negative control')
        self.start_gate()
        t0 = time.monotonic()
        time.sleep(3.0)   # the new gate is LOCKED, the producer is gone: only zeros may flow
        msgs = self.probe.cmd_since(t0)
        self.assertGreater(len(msgs), 100, 'stream did not resume with the new gate')
        self.assertEqual([m for m in msgs if not is_zero(m[1])], [],
                         'the held command of the dead gate was sent again')
        self.rearm()

    def test_04_ros2_control_node_sigkill_leaves_silence(self):
        if not F2A_ON:
            self.skipTest('negative control')
        self.probe.start_producer(joint=(0.2, 0, 0, 0, 0, 0))
        t0 = time.monotonic()
        self.assertTrue(self.probe.wait_until(lambda: len(self.nonzero_after(t0)) > 20, 10.0))
        os.kill(_ACTIONS['ros2_control'].process_details['pid'], signal.SIGKILL)
        t_kill = time.monotonic()
        time.sleep(1.5)
        msgs = self.probe.cmd_since(t_kill)
        last = max((t - t_kill for t, _ in msgs), default=0.0)
        print('F2A ros2_control_node SIGKILL: last message at +%.0f ms, messages after kill=%d'
              % (1e3 * last, len(msgs)))
        self.assertEqual(self.probe.cmd_since(t_kill + 0.1), [], 'the stream continued after ros2_control_node died')
        self.probe.stop_producer()


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    def test_exit_codes(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info, allowable_exit_codes=[0, -2, -6, -9, -15, 1])
