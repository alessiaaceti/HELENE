"""Shared helpers of the safety gate launch tests (ROS graph isolated on localhost)."""
import math
import os
import random
import threading
import time

# Isolate from any real robot or other ROS graph on this machine/network. Set before rclpy is used.
os.environ['ROS_LOCALHOST_ONLY'] = '1'
os.environ['ROS_DOMAIN_ID'] = str(random.randint(100, 200))

import rclpy  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from rclpy.node import Node  # noqa: E402
from geometry_msgs.msg import TwistStamped  # noqa: E402
from std_msgs.msg import Float64MultiArray  # noqa: E402

TWIST_OUT = '/servo_node/delta_twist_cmds'
JOINT_OUT = '/helene_velocity_controller/commands'
TWIST_IN = '/helene/cmd_twist_raw'
JOINT_IN = '/helene/cmd_joint_raw'


class Probe(Node):
    """Records every message on the final topics with a monotonic receive time and can produce."""

    def __init__(self, name='gate_probe', twist_out=TWIST_OUT, joint_out=JOINT_OUT):
        super().__init__(name)
        self.lock = threading.Lock()
        self.twist = []   # (t, (lx, ly, lz, ax, ay, az))
        self.joint = []   # (t, tuple)
        self.create_subscription(TwistStamped, twist_out, self._on_twist, 100)
        self.create_subscription(Float64MultiArray, joint_out, self._on_joint, 100)
        self.twist_pub = self.create_publisher(TwistStamped, TWIST_IN, 10)
        self.joint_pub = self.create_publisher(Float64MultiArray, JOINT_IN, 10)
        self._producer = None
        self._stop = threading.Event()

    def _on_twist(self, m):
        v = (m.twist.linear.x, m.twist.linear.y, m.twist.linear.z,
             m.twist.angular.x, m.twist.angular.y, m.twist.angular.z)
        with self.lock:
            self.twist.append((time.monotonic(), v))

    def _on_joint(self, m):
        with self.lock:
            self.joint.append((time.monotonic(), tuple(m.data)))

    # ---- in-process producer, 100 Hz
    def start_producer(self, twist=(0.0,) * 6, joint=(0.0,) * 6, hz=100.0):
        self.stop_producer()
        self._stop.clear()

        def run():
            period = 1.0 / hz
            nxt = time.monotonic()
            while not self._stop.is_set():
                t = TwistStamped()
                t.header.stamp = self.get_clock().now().to_msg()
                t.header.frame_id = 'base_link'
                (t.twist.linear.x, t.twist.linear.y, t.twist.linear.z,
                 t.twist.angular.x, t.twist.angular.y, t.twist.angular.z) = [float(x) for x in twist]
                self.twist_pub.publish(t)
                self.joint_pub.publish(Float64MultiArray(data=[float(x) for x in joint]))
                nxt += period
                time.sleep(max(0.0, nxt - time.monotonic()))

        self._producer = threading.Thread(target=run, daemon=True)
        self._producer.start()

    def stop_producer(self):
        if self._producer:
            self._stop.set()
            self._producer.join(2.0)
            self._producer = None

    # ---- queries
    def mark(self):
        return time.monotonic()

    def twist_since(self, t0):
        with self.lock:
            return [(t, v) for t, v in self.twist if t >= t0]

    def joint_since(self, t0):
        with self.lock:
            return [(t, v) for t, v in self.joint if t >= t0]

    def wait_until(self, pred, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if pred():
                return True
            time.sleep(0.005)
        return pred()


def is_zero(v, tol=0.0):
    return all(abs(x) <= tol for x in v)


class Spinner:
    def __init__(self, node):
        self.exec = SingleThreadedExecutor()
        self.exec.add_node(node)
        self.th = threading.Thread(target=self.exec.spin, daemon=True)
        self.th.start()

    def stop(self):
        self.exec.shutdown()
        self.th.join(2.0)


def percentile(xs, q):
    xs = sorted(xs)
    if not xs:
        return math.nan
    k = min(len(xs) - 1, max(0, int(math.ceil(q * len(xs))) - 1))
    return xs[k]
