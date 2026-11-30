#!/usr/bin/env python3
"""Hand-guiding demo in simulation: a virtual operator pushes the handle, the admittance loop
(helene_force_servo_teleop -> safety_gate -> MoveIt Servo -> velocity controller) moves the arm.

The operator publishes on /sim/hand_wrench the force the SENSOR would read; sim_force_sensor adds
noise/offset/drift/rate. Profiles follow the real hand-guiding bags (|F| <= ~4 N, smooth ramps, tremor).
Measured on the tool frame (axis_6 in base_link): reaction latency, steady speed, travel, stop time after
release, off-axis motion, creep at rest. Writes JSON + CSV and exits non zero if a criterion fails.

  ros2 run controller_helene sim_hand_guiding_demo.py --out /tmp/demo
"""
import argparse
import csv
import json
import math
import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import WrenchStamped
from rclpy.node import Node
from rclpy.parameter import Parameter
from tf2_ros import Buffer, TransformListener

REST_S = 3.0
PUSH_S = 3.0
RAMP_S = 0.4
RELEASE_S = 3.0
DIRS = {'+X': (1, 0, 0), '-X': (-1, 0, 0), '+Y': (0, 1, 0), '-Y': (0, -1, 0), '+Z': (0, 0, 1), '-Z': (0, 0, -1)}
# criteria (ASSUMED, to be tightened on the robot)
MAX_LATENCY = 0.8        # s from push start to 1 mm/s
MAX_STOP_TIME = 1.5      # s from release to < 0.5 mm/s
MAX_REST_SPEED = 0.5e-3  # m/s with no hand on the sensor
MAX_OFFAXIS = 0.35       # off-axis travel / on-axis travel


def smoothstep(x):
    x = min(max(x, 0.0), 1.0)
    return x * x * (3 - 2 * x)


class Demo(Node):
    def __init__(self, a):
        super().__init__('sim_hand_guiding_demo', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.a = a
        self.pub = self.create_publisher(WrenchStamped, '/sim/hand_wrench', 10)
        self.tfb = Buffer()
        self.tfl = TransformListener(self.tfb, self)
        self.rng = np.random.default_rng(a.seed)
        self.rows = []

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def tf(self):
        try:
            t = self.tfb.lookup_transform('base_link', 'axis_6', rclpy.time.Time())
        except Exception:
            return None
        q = t.transform.rotation
        x, y, z, w = q.x, q.y, q.z, q.w
        R = np.array([[1 - 2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                      [2*(x*y+z*w), 1 - 2*(x*x+z*z), 2*(y*z-x*w)],
                      [2*(x*z-y*w), 2*(y*z+x*w), 1 - 2*(x*x+y*y)]])
        p = t.transform.translation
        return R, np.array([p.x, p.y, p.z])

    def run(self):
        # wait for TF and sim clock
        t_end = time.time() + 90
        while time.time() < t_end and (self.tf() is None or self.now_s() <= 0):
            rclpy.spin_once(self, timeout_sec=0.05)
        if self.tf() is None:
            print('no TF base_link->axis_6', file=sys.stderr)
            return 2
        # schedule: rest (tare of the teleop needs ~2.5 s at 40 Hz), then per direction push + release
        sched = [('rest0', None, REST_S + 3.0)]
        for name in self.a.dirs.split(','):
            sched.append((name, name, PUSH_S))
            sched.append((name + '_rel', None, RELEASE_S))
        t0 = self.now_s()
        seg_t = []
        acc = t0
        for n, d, dur in sched:
            seg_t.append((n, d, acc, acc + dur))
            acc += dur
        rate_dt = 0.01
        next_t = t0
        tremor_ph = self.rng.uniform(0, 6.28, 3)
        while self.now_s() < acc + 0.5:
            rclpy.spin_once(self, timeout_sec=0.002)
            t = self.now_s()
            if t < next_t:
                continue
            next_t += rate_dt
            seg = next((s for s in seg_t if s[2] <= t < s[3]), None)
            d_base = np.zeros(3)
            if seg and seg[1]:
                tl = t - seg[2]
                env = smoothstep(tl / RAMP_S) * (1.0 - smoothstep((tl - (PUSH_S - RAMP_S)) / RAMP_S))
                d_base = np.array(DIRS[seg[1]], float) * self.a.force * env
                d_base += 0.05 * np.sin(2 * math.pi * 8.0 * t + tremor_ph) * (env > 0)   # 8 Hz tremor
            tfv = self.tf()
            if tfv is None:
                continue
            R, p = tfv
            # teleop: f_base = R * (-fx, -fy, +fz)  =>  reading = diag(-1,-1,1) R^T f_base
            r = np.diag([-1.0, -1.0, 1.0]) @ (R.T @ d_base)
            m = WrenchStamped()
            m.header.stamp = self.get_clock().now().to_msg()
            m.header.frame_id = 'axis_6'
            m.wrench.force.x, m.wrench.force.y, m.wrench.force.z = map(float, r)
            self.pub.publish(m)
            self.rows.append((t - t0, seg[0] if seg else '', *p, *d_base))
        return self.evaluate(seg_t, t0)

    def evaluate(self, seg_t, t0):
        A = np.array([[r[0], *r[2:5], *r[5:8]] for r in self.rows])   # t, pos, force
        t, P, F = A[:, 0], A[:, 1:4], A[:, 4:7]
        # velocity: central difference on 50 ms
        k = 5
        V = np.zeros_like(P)
        V[k:-k] = (P[2*k:] - P[:-2*k]) / (t[2*k:, None] - t[:-2*k, None])
        sp = np.linalg.norm(V, axis=1)
        res = {'segments': [], 'pass': True}
        for i, (n, d, s, e) in enumerate(seg_t):
            s -= t0
            e -= t0
            msk = (t >= s) & (t < e)
            if d:
                u = np.array(DIRS[d], float)
                on = V @ u
                m = {'name': n, 'dir': d, 'force_N': self.a.force}
                lat = next((t[j] - s for j in np.where(msk & (on > 1e-3))[0]), None)
                disp = P[np.where(msk)[0][-1]] - P[np.where(msk)[0][0]]
                m.update(latency_s=lat, steady_speed_mm_s=float(np.median(on[msk & (t > s + 1.0)]) * 1e3),
                         travel_mm=float(disp @ u * 1e3),
                         offaxis_ratio=float(np.linalg.norm(disp - (disp @ u) * u) / max(abs(disp @ u), 1e-9)))
                m['ok'] = (lat is not None and lat <= MAX_LATENCY and m['travel_mm'] > 2.0
                           and m['offaxis_ratio'] <= MAX_OFFAXIS)
            else:
                prev = seg_t[i - 1][1] if i else None
                m = {'name': n}
                if prev:     # stop time after release
                    stop = next((t[j] - s for j in np.where(msk & (sp < 0.5e-3))[0]), None)
                    m['stop_time_s'] = stop
                    m['ok'] = stop is not None and stop <= MAX_STOP_TIME
                else:        # rest: creep from offset/drift
                    late = msk & (t > s + 1.0)
                    m['max_rest_speed_mm_s'] = float(sp[late].max() * 1e3) if late.any() else 0.0
                    m['ok'] = (not late.any()) or sp[late].max() <= MAX_REST_SPEED
                if prev is None and n != 'rest0':
                    m['ok'] = True
            m['ok'] = bool(m['ok'])
            res['segments'].append(m)
            res['pass'] &= bool(m['ok'])
        # final quiet: rest windows after release already checked via stop time; also check last 1.5 s
        res['final_speed_mm_s'] = float(sp[t > t[-1] - 1.5].max() * 1e3)
        res['pass'] &= res['final_speed_mm_s'] <= MAX_REST_SPEED * 1e3
        return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', default='/tmp/handguiding_demo')
    ap.add_argument('--force', type=float, default=2.0, help='peak hand force [N] (bags: <= 4)')
    ap.add_argument('--dirs', default='+X,-X,+Y,-Y,+Z,-Z')
    ap.add_argument('--seed', type=int, default=1)
    a, _ = ap.parse_known_args()
    rclpy.init()
    n = Demo(a)
    rc = n.run()
    if isinstance(rc, int):
        sys.exit(rc)
    import os
    os.makedirs(a.out, exist_ok=True)
    with open(os.path.join(a.out, 'result.json'), 'w') as f:
        json.dump(rc, f, indent=1)
    with open(os.path.join(a.out, 'trace.csv'), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['t', 'seg', 'x', 'y', 'z', 'Fx_hand', 'Fy_hand', 'Fz_hand'])
        w.writerows(n.rows)
    print(json.dumps(rc, indent=1))
    print('PASS' if rc['pass'] else 'FAIL')
    sys.exit(0 if rc['pass'] else 1)


if __name__ == '__main__':
    main()
