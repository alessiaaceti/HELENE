#!/usr/bin/env python3
"""Source level guard: only the safety gate (and the hardware interface for joint_commands) may
create a publisher on the final command topics. A regression test for the bypasses closed in F1;
it does NOT replace the runtime check of the gate (a node can build the name at run time)."""
import os
import re
import sys
import unittest

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
FINAL = ['/servo_node/delta_twist_cmds', '/helene_velocity_controller/commands',
         'helene_trajectory_controller/joint_commands', 'joint_trajectory']
ALLOWED = {
    '/servo_node/delta_twist_cmds': {'src/safety_gate_node.cpp'},
    '/helene_velocity_controller/commands': {'src/safety_gate_node.cpp'},
    'helene_trajectory_controller/joint_commands': {'src/helene_hardware_interface.cpp'},
    'joint_trajectory': set(),
}
EXT = ('.cpp', '.hpp', '.py', '.yaml')


def sources():
    for base in ('src', 'launch', 'scripts', 'include', 'config'):
        for d, _, files in os.walk(os.path.join(ROOT, base)):
            for f in files:
                if f.endswith(EXT):
                    yield os.path.join(d, f)


class TestNoBypass(unittest.TestCase):
    def test_no_producer_creates_a_publisher_on_a_final_topic(self):
        bad = []
        for path in sources():
            rel = os.path.relpath(path, ROOT)
            text = open(path, encoding='utf-8').read()
            lines = text.splitlines()
            for i, line in enumerate(lines):
                for topic in FINAL:
                    if topic not in line:
                        continue
                    window = ' '.join(lines[max(0, i - 2):i + 1])
                    is_pub = 'create_publisher' in window or 'declare_parameter' in window and 'output' in window
                    if is_pub and rel not in ALLOWED[topic]:
                        bad.append('%s:%d publishes %s' % (rel, i + 1, topic))
        self.assertEqual(bad, [], '\n'.join(bad))

    def test_servo_output_goes_to_the_gate(self):
        text = open(os.path.join(ROOT, 'config/servo_params.yaml')).read()
        m = re.search(r'command_out_topic:\s*"([^"]+)"', text)
        self.assertIsNotNone(m)
        self.assertEqual(m.group(1), '/helene/cmd_joint_raw')

    def test_default_output_topics_of_the_producers_are_the_gate_inputs(self):
        expect = {
            'src/helene_force_servo_teleop.cpp': '/helene/cmd_twist_raw',
            'src/helene_joystick_teleop.cpp': '/helene/cmd_twist_raw',
            'src/force_feedback_node.cpp': '/helene/cmd_joint_raw',
            'src/screw_insertion_node.cpp': '/helene/cmd_joint_raw',
        }
        for rel, topic in expect.items():
            self.assertIn(topic, open(os.path.join(ROOT, rel)).read(), rel)
        self.assertIn('/helene/cmd_twist_raw', open(os.path.join(ROOT, 'src/screw_insertion_node.cpp')).read())
        self.assertIn('/helene/cmd_joint_raw', open(os.path.join(ROOT, 'scripts/sim_go_to_start.py')).read())
        self.assertIn('/helene/cmd_twist_raw', open(os.path.join(ROOT, 'launch/helene_real_spacenav.launch.py')).read())

    def test_the_python_esp32_bridge_is_gone_from_the_launch_files(self):
        for f in ('launch/helene_real.launch.py', 'launch/helene_real_spacenav.launch.py'):
            text = open(os.path.join(ROOT, f)).read()
            self.assertNotIn("Node('esp32_command_bridge')", text, f)
            self.assertNotIn('esp32_bridge_node,', text, f)
            self.assertNotIn('esp32_bridge,', text, f)

    def test_every_launch_that_starts_servo_also_starts_the_gate(self):
        for f in ('launch/helene_real.launch.py', 'launch/helene_real_spacenav.launch.py',
                  'launch/helene_servo.launch.py', 'launch/helene_simulation.launch.py'):
            text = open(os.path.join(ROOT, f)).read()
            self.assertIn("executable='safety_gate_node'", text, f)
            self.assertIn('safety_gate', text.split('return LaunchDescription')[-1], f)

    def test_every_launch_starting_raw_meas_to_wrench_passes_scale_factor_1000(self):
        """P6: the node default is 100 (forces 10x too large); every launch must say 1000.0."""
        found = 0
        for d, _, files in os.walk(os.path.join(ROOT, 'launch')):
            for f in files:
                if not f.endswith('.py'):
                    continue
                with open(os.path.join(d, f), encoding='utf-8') as fh:
                    text = fh.read()
                for m in re.finditer(r"executable='raw_meas_to_wrench'", text):
                    start = text.rfind('Node(', 0, m.start())
                    depth, i = 0, start + len('Node')
                    while True:
                        c = text[i]
                        depth += (c == '(') - (c == ')')
                        i += 1
                        if depth == 0:
                            break
                    block = text[start:i]
                    found += 1
                    self.assertRegex(block, r"'scale_factor':\s*1000\.0", '%s: raw_meas_to_wrench without scale_factor 1000.0' % f)
        self.assertGreaterEqual(found, 2)

    def test_hardware_interface_has_the_gate_alive_check_and_the_xacro_passes_it(self):
        with open(os.path.join(ROOT, 'src/helene_hardware_interface.cpp'), encoding='utf-8') as fh:
            cpp = fh.read()
        self.assertIn('/helene/gate_alive', cpp)
        with open(os.path.join(ROOT, '../hw_description/urdf/helene_hw.urdf.xacro'), encoding='utf-8') as fh:
            xacro = fh.read()
        self.assertRegex(xacro, r'gate_alive_timeout">\$\(arg gate_alive_timeout\)')
        self.assertRegex(xacro, r'name="gate_alive_timeout" default="0\.15"')


if __name__ == '__main__':
    unittest.main()
