#!/usr/bin/env python3
"""Realistic force sensor model for the simulation (replaces the ideal Gazebo wrench).

  /sim/ft_ideal   (WrenchStamped, from the Gazebo bridge: contact force through the q7 spring)
+ /sim/hand_wrench (WrenchStamped, virtual operator: what the sensor would read from the hand)
  -> noise, session offset, drift, quantization, jittered 35-50 Hz rate, delay
  -> /force_torque_sensor (WrenchStamped), the topic every controller already reads.

Every number is either MEASURED (data package 2026-11-11, see ASSUNZIONI_SIM.md) or ASSUMED
and labelled so. Swap the ASSUMED values when real data exist. Torques are 0 as on the real sensor.
"""
import math
from collections import deque

import numpy as np
import rclpy
from geometry_msgs.msg import WrenchStamped
from rclpy.node import Node


class SimForceSensor(Node):
    def __init__(self):
        super().__init__('sim_force_sensor')
        d = self.declare_parameter
        # MEASURED (helene-sensor/caratterizzazione_sensore_da_data_package.md)
        self.noise_std = d('noise_std', 0.050).value          # N, 1 sigma; measured 0.017..0.100
        self.offset_max = d('offset_max', 0.22).value         # N, session offset +-; measured
        self.drift_slope_std = d('drift_slope_std', 0.003).value  # N/s; measured up to ~0.005
        self.drift_slope_max = d('drift_slope_max', 0.005).value
        self.drift_tau = d('drift_slope_period', 20.0).value  # s, slope re-drawn (ASSUMED)
        self.period_min = d('period_min', 0.020).value        # s; measured 20..27 ms, max 34
        self.period_max = d('period_max', 0.027).value
        self.quantum = d('quantum', 0.001).value              # N; measured 1 mN
        # ASSUMED
        self.delay = d('delay', 0.0).value                    # s extra latency of the chain
        self.seed = d('seed', 1).value
        self.stuck_after = d('stuck_after', -1.0).value       # s: freeze output (blind-sensor test), <0 off
        self.rng = np.random.default_rng(self.seed)
        self.offset = self.rng.uniform(-self.offset_max, self.offset_max, 3)
        self.slope = np.zeros(3)
        self.drift = np.zeros(3)
        self.ideal = np.zeros(3)
        self.hand = np.zeros(3)
        self.t_last = None
        self.t_slope = None
        self.next_pub = None
        self.queue = deque()
        self.frame = d('frame_id', 'axis_6').value
        self.create_subscription(WrenchStamped, '/sim/ft_ideal', self.on_ideal, 20)
        self.create_subscription(WrenchStamped, '/sim/hand_wrench', self.on_hand, 20)
        self.pub = self.create_publisher(WrenchStamped, '/force_torque_sensor', 10)
        self.create_timer(0.002, self.tick)
        self.t0 = None
        self.get_logger().info(
            f'sim sensor: noise {self.noise_std*1e3:.0f} mN, offset {np.round(self.offset,3)} N, '
            f'{1/self.period_max:.0f}-{1/self.period_min:.0f} Hz, delay {self.delay*1e3:.0f} ms')

    def on_ideal(self, m):
        self.ideal = np.array([m.wrench.force.x, m.wrench.force.y, m.wrench.force.z])

    def on_hand(self, m):
        self.hand = np.array([m.wrench.force.x, m.wrench.force.y, m.wrench.force.z])

    def tick(self):
        t = self.get_clock().now().nanoseconds * 1e-9
        if t <= 0.0:
            return
        if self.t0 is None:
            self.t0 = t
            self.t_last = t
            self.t_slope = t
            self.next_pub = t
        dt = t - self.t_last
        self.t_last = t
        if t - self.t_slope >= self.drift_tau:      # new drift slope (bounded)
            self.t_slope = t
            self.slope = np.clip(self.rng.normal(0, self.drift_slope_std, 3),
                                 -self.drift_slope_max, self.drift_slope_max)
        self.drift += self.slope * dt
        if t >= self.next_pub:
            self.next_pub = t + self.rng.uniform(self.period_min, self.period_max)
            f = self.ideal + self.hand + self.offset + self.drift + self.rng.normal(0, self.noise_std, 3)
            f = np.round(f / self.quantum) * self.quantum
            if 0.0 <= self.stuck_after <= t - self.t0:
                f = self.frozen if hasattr(self, 'frozen') else f
                self.frozen = f
            self.queue.append((t + self.delay, f))
        while self.queue and self.queue[0][0] <= t:
            _, f = self.queue.popleft()
            m = WrenchStamped()
            m.header.stamp = self.get_clock().now().to_msg()
            m.header.frame_id = self.frame
            m.wrench.force.x, m.wrench.force.y, m.wrench.force.z = (float(f[0]), float(f[1]), float(f[2]))
            self.pub.publish(m)


def main():
    rclpy.init()
    rclpy.spin(SimForceSensor())


if __name__ == '__main__':
    main()
