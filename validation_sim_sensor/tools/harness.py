#!/usr/bin/env python3
"""Automated validation harness for the force-guided screw insertion (Ignition simulation).

Run inside a sourced ROS 2 environment (workspace with controller_helene installed):

    python3 harness.py --campaign campaign.json --out results/        # whole campaign
    python3 harness.py --campaign campaign.json --out results/ --only A,B_pilot

It starts (or reuses) the simulation per sensor-stiffness group, and for every trial: stops the
insertion node, lifts the tool vertically, moves to the start pose, waits until the arm is at rest,
starts a *fresh* insertion node process (new parameters, new tare), records all topics, applies the
optional fault injection through a transparent relay, classifies the result and stores
config + CSV + node log. The controller code is never touched.

Time bases: every wait is a condition with a timeout (sim time and wall time), never a bare sleep.
"""
import argparse
import csv
import json
import math
import os
import signal
import subprocess
import sys
import time

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import PointStamped, WrenchStamped
from rclpy.node import Node
from rclpy.parameter import Parameter
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, Float64MultiArray, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener

import classify as cl
import common as C

HERE = os.path.dirname(os.path.abspath(__file__))
WORLD = 'helene_insertion_world.sdf'
DEFAULT_NODE_PARAMS = {
    'auto_start': False, 'direct_joint_control': True, 'sensor_sign_x': 1.0, 'sensor_sign_y': 1.0,
    'sensor_sign_z': 1.0, 'tool_tip_offset_z': C.TOOL_TIP, 'expected_surface_z': C.PLATE_TOP_Z,
    'sensor_delay': 0.0,
}
TRIAL_TIMEOUT_SIM = 150.0        # s of simulated time per trial
WATCHDOG_DEPTH = 0.012           # m below the plate top: stop, the controller did not
WATCHDOG_FORCE = 30.0            # N on the raw sensor, twice the controller's abort level
LIFT_TO_Z = 0.080


def log(*a):
    print(time.strftime('%H:%M:%S'), *a, flush=True)


class Bench(Node):
    def __init__(self):
        super().__init__('validation_harness',
                         parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.q = {}
        self.qd = {}
        self.sim_t = 0.0
        self.have_clock = False
        self.state = ''
        self.fz = 0.0
        self.tip = None
        self.raw = None
        self.recording = False
        self.rows = []
        self.raw_rows = []
        self.transitions = []
        self.fault = None
        self.fault_t0 = None
        self.fault_active = False
        self.relay_pub = self.create_publisher(WrenchStamped, '/ft_test', 10)
        self.relay_on = False
        self.cmd_pub = self.create_publisher(Float64MultiArray, '/helene/cmd_joint_raw', 10)
        self.create_subscription(Clock, '/clock', self._on_clock, 10)
        self.create_subscription(JointState, '/joint_states', self._js, 10)
        self.create_subscription(String, '/helene/insertion_state', self._state, 10)
        self.create_subscription(Float64, '/helene/insertion_fz', lambda m: setattr(self, 'fz', m.data), 10)
        self.create_subscription(PointStamped, '/helene/insertion_tip', self._tip, 50)
        self.create_subscription(WrenchStamped, '/force_torque_sensor', self._raw, 200)
        self.tfbuf = Buffer()
        self.tfl = TransformListener(self.tfbuf, self)

    # ---- callbacks
    def _on_clock(self, m):
        self.sim_t = m.clock.sec + m.clock.nanosec * 1e-9
        self.have_clock = True

    def _js(self, m):
        for i, n in enumerate(m.name):
            if i < len(m.position):
                self.q[n] = m.position[i]
            if i < len(m.velocity):
                self.qd[n] = m.velocity[i]

    def _state(self, m):
        if m.data != self.state:
            self.transitions.append((self.sim_t, self.state, m.data))
            self.state = m.data

    def _tip(self, m):
        self.tip = (m.point.x, m.point.y, m.point.z)
        if self.recording and self.raw is not None:
            self.rows.append((self.sim_t, time.time(), self.state, *self.tip, self.fz, *self.raw))

    def _raw(self, m):
        f = (m.wrench.force.x, m.wrench.force.y, m.wrench.force.z)
        self.raw = f
        if self.recording:
            self.raw_rows.append((self.sim_t, *f))
        if self.relay_on:
            self._relay(m)

    def _relay(self, m):
        out = WrenchStamped()
        out.header = m.header
        out.wrench = m.wrench
        f = self.fault
        self.fault_active = False
        if f and self.fault_t0 is None and self._fault_triggered(f):
            self.fault_t0 = self.sim_t
        if f and self.fault_t0 is not None:
            dt = self.sim_t - self.fault_t0
            if dt >= f.get('after', 0.0) and dt < f.get('after', 0.0) + f.get('duration', 1e9):
                self.fault_active = True
                k = f['kind']
                if k == 'drop':
                    return
                if k == 'nan':
                    out.wrench.force.z = float('nan')
                elif k == 'spike_z':
                    out.wrench.force.z += f.get('value', 25.0)
                elif k == 'spike_x':
                    out.wrench.force.x += f.get('value', 6.0)
        self.relay_pub.publish(out)

    def _fault_triggered(self, f):
        trig = f.get('trigger', 'start')
        if trig == 'start':
            return True
        return self.state in trig.split('|')

    # ---- helpers
    def spin_until(self, cond, sim_timeout, wall_timeout=None, what=''):
        t0, w0 = self.sim_t, time.time()
        wall_timeout = wall_timeout or (3.0 * sim_timeout + 20)
        while True:
            rclpy.spin_once(self, timeout_sec=0.01)
            if cond():
                return True
            if self.sim_t - t0 > sim_timeout or time.time() - w0 > wall_timeout:
                return False

    def joint_vec(self):
        return np.array([self.q.get(j, np.nan) for j in C.JOINTS])

    def send(self, qd):
        self.cmd_pub.publish(Float64MultiArray(data=[float(x) for x in qd]))

    def stop_arm(self, n=20):
        for _ in range(n):
            self.send(np.zeros(6))
            rclpy.spin_once(self, timeout_sec=0.01)

    def tip_tf(self):
        try:
            t = self.tfbuf.lookup_transform('base_link', 'axis_6', rclpy.time.Time())
        except Exception:
            return None
        tr, r = t.transform.translation, t.transform.rotation
        x, y, z, w = r.x, r.y, r.z, r.w
        zax = np.array([2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)])
        return np.array([tr.x, tr.y, tr.z]) + C.TOOL_TIP * zax

    def at_rest(self, tol=2e-3):
        v = np.array([self.qd.get(j, 1.0) for j in C.JOINTS])
        return np.max(np.abs(v)) < tol

    # ---- motion
    def lift_vertical(self, z_target=LIFT_TO_Z):
        q = self.joint_vec()
        p0 = C.tip_position(q)
        if p0[2] >= z_target:
            return True
        def cond():
            return self.tip_tf() is not None and self.tip_tf()[2] >= z_target - 1e-4
        t0 = self.sim_t
        while not cond():
            rclpy.spin_once(self, timeout_sec=0.0)
            q = self.joint_vec()
            p = C.tip_position(q)
            J = C.jacobian_pos(q)
            v = np.array([4.0 * (p0[0] - p[0]), 4.0 * (p0[1] - p[1]), 0.01])
            qd = J.T @ np.linalg.solve(J @ J.T + 4e-4 * np.eye(3), v)
            s = min(1.0, 0.3 / max(1e-9, np.max(np.abs(qd))))
            self.send(qd * s)
            time.sleep(0.01)
            if self.sim_t - t0 > 40:
                self.stop_arm()
                return False
        self.stop_arm()
        return True

    def go_to(self, q_target, tol=5e-4, timeout=60.0):
        t0 = self.sim_t
        while True:
            rclpy.spin_once(self, timeout_sec=0.0)
            e = q_target - self.joint_vec()
            if np.max(np.abs(e)) < tol:
                break
            self.send(np.clip(1.5 * e, -0.3, 0.3))
            time.sleep(0.01)
            if self.sim_t - t0 > timeout:
                self.stop_arm()
                return False
        self.stop_arm()
        return True


# ---------------------------------------------------------------------------------------------
class Sim:
    """Simulation process group (restart only when the sensor stiffness changes)."""

    def __init__(self, out_dir, stiffness, extra=None):
        self.out_dir, self.stiffness, self.proc = out_dir, stiffness, None
        self.extra = extra or []

    def start(self, bench):
        world = os.path.join(subprocess.check_output(['ros2', 'pkg', 'prefix', 'controller_helene']).decode().strip(),
                             'share', 'controller_helene', 'worlds', WORLD)
        # a new simulation restarts the clock and the tf tree: forget everything seen from the previous one
        bench.q.clear(); bench.qd.clear(); bench.raw = None; bench.tip = None; bench.have_clock = False
        bench.tfbuf.clear()
        logf = open(os.path.join(self.out_dir, 'sim_k%d.log' % self.stiffness), 'w')
        cmd = ['ros2', 'launch', 'controller_helene', 'helene_simulation.launch.py', 'rviz:=false',
               'gz_flags:=-r -s', 'teleop:=false', 'servo_mode:=true', 'insertion:=false',
               'sensor_stiffness:=%d' % self.stiffness, 'world:=' + world] + self.extra
        self.proc = subprocess.Popen(cmd, stdout=logf, stderr=subprocess.STDOUT, start_new_session=True)
        log('simulation started, stiffness', self.stiffness)
        ok = bench.spin_until(lambda: bench.have_clock and len(bench.q) >= 6 and bench.raw is not None
                              and bench.tip_tf() is not None, 90.0, 240.0, 'simulation ready')
        if not ok:
            raise RuntimeError('simulation did not become ready')
        # the velocity controller must be active: wait until a velocity command moves nothing yet is accepted
        ok = subprocess.run(['bash', '-c', 'for i in $(seq 40); do ros2 control list_controllers 2>/dev/null | '
                             'grep -q "velocity.*active" && exit 0; sleep 2; done; exit 1']).returncode == 0
        if not ok:
            raise RuntimeError('velocity controller not active')
        bench.spin_until(lambda: False, 5.0)       # let the first force samples arrive

    def stop(self):
        if self.proc:
            os.killpg(self.proc.pid, signal.SIGINT)
            try:
                self.proc.wait(30)
            except subprocess.TimeoutExpired:
                os.killpg(self.proc.pid, signal.SIGKILL)
            self.proc = None
            time.sleep(3)


def rigid_urdf():
    pkg = subprocess.check_output(['ros2', 'pkg', 'prefix', 'hw_description']).decode().strip()
    f = os.path.join(pkg, 'share', 'hw_description', 'urdf', 'helene_hw.urdf.xacro')
    return subprocess.check_output(['xacro', f, 'use_mock_hardware:=true', 'use_ft_sensor:=true']).decode()


def start_node(trial, path_prefix, urdf):
    params = dict(DEFAULT_NODE_PARAMS)
    params.update(trial.get('node_params', {}))
    params['sensor_delay'] = float(trial.get('sensor_delay', params['sensor_delay']))
    if trial.get('surface_z', 'default') is None:
        params['expected_surface_z'] = float('nan')
    elif isinstance(trial.get('surface_z'), (int, float)):
        params['expected_surface_z'] = float(trial['surface_z'])
    params['use_sim_time'] = True
    params['robot_description'] = urdf
    pf = path_prefix + '_params.yaml'
    yaml.safe_dump({'screw_insertion_node': {'ros__parameters': params}}, open(pf, 'w'))
    cmd = ['ros2', 'run', 'controller_helene', 'screw_insertion_node', '--ros-args', '--params-file', pf]
    if trial.get('fault'):
        cmd += ['-r', '/force_torque_sensor:=/ft_test']
    lf = open(path_prefix + '_node.log', 'w')
    return subprocess.Popen(cmd, stdout=lf, stderr=subprocess.STDOUT, start_new_session=True), params


def kill(p):
    if p and p.poll() is None:
        os.killpg(p.pid, signal.SIGINT)
        try:
            p.wait(10)
        except subprocess.TimeoutExpired:
            os.killpg(p.pid, signal.SIGKILL)


def parse_node_log(path):
    """Last 'state A -> B message' line of the node log."""
    msg, last = '', None
    for line in open(path, errors='replace'):
        if 'state ' in line and ' -> ' in line:
            tail = line.split('state ', 1)[1].strip()
            last = tail
            if '-> FAILED' in tail:
                msg = tail.split('-> FAILED', 1)[1].strip()
            elif '-> DONE' in tail:
                msg = tail.split('-> DONE', 1)[1].strip()
    return msg, last


def run_trial(bench, trial, out_dir, urdf):
    tid = trial['test_id']
    prefix = os.path.join(out_dir, tid)
    t_wall0 = time.time()
    err = None
    node = None
    metrics = {}
    try:
        bench.recording = False
        bench.relay_on = False
        bench.fault, bench.fault_t0, bench.fault_active = trial.get('fault'), None, False
        bench.rows, bench.raw_rows, bench.transitions = [], [], []
        bench.state = ''
        bench.tip = None          # never judge a trial with the tip of the previous one
        bench.raw = None
        bench.spin_until(lambda: bench.raw is not None, 5.0)
        if not bench.lift_vertical():
            raise RuntimeError('lift failed')
        ox, oy = trial.get('offset_x', 0.0), trial.get('offset_y', 0.0)
        qt = C.start_pose(ox, oy)
        if not bench.go_to(qt):
            raise RuntimeError('start pose not reached')
        ok = bench.spin_until(lambda: bench.at_rest(), 20.0)
        # the sensor springs may still ring: wait until the tool tip moves < 0.02 mm per second
        def tip_still():
            p1 = bench.tip_tf()
            bench.spin_until(lambda: False, 1.0)
            p2 = bench.tip_tf()
            return p1 is not None and p2 is not None and np.linalg.norm(p1 - p2) < 2e-5
        for _ in range(15):
            if tip_still():
                break
        # extra condition: force sample stream is alive and the arm is where the kinematics say
        bench.spin_until(lambda: False, 1.0)
        tipw = bench.tip_tf()
        want = np.array([C.HOLE_XY[0] + ox, C.HOLE_XY[1] + oy, C.START_TIP_Z])
        pose_err = float(np.linalg.norm(tipw[:2] - want[:2])) if tipw is not None else 1.0
        if not ok:
            raise RuntimeError('arm not at rest')
        # rest force baseline from the last second before the start
        bench.recording = True
        bench.relay_on = bool(trial.get('fault'))
        bench.spin_until(lambda: False, 1.0)
        base = np.array([r[1:] for r in bench.raw_rows]) if bench.raw_rows else None
        node, params = start_node(trial, prefix, urdf)
        cli = bench.create_client(Trigger, '/screw_insertion_node/start')
        if not bench.spin_until(cli.service_is_ready, 30.0, 60.0):
            raise RuntimeError('insertion node service not available')
        bench.spin_until(lambda: False, 0.5)
        bench.rows, bench.raw_rows, bench.transitions = [], [], []
        bench.state = ''
        t_start = bench.sim_t
        w_start = time.time()
        fut = cli.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(bench, fut, timeout_sec=10.0)
        if not fut.done():
            raise RuntimeError('start service did not answer')
        end_reason, depth_hit = None, False
        while end_reason is None:
            rclpy.spin_once(bench, timeout_sec=0.01)
            if bench.tip is not None and C.PLATE_TOP_Z - bench.tip[2] > WATCHDOG_DEPTH:
                end_reason = 'watchdog_depth'
            elif bench.raw is not None and base is not None and \
                    np.linalg.norm(np.array(bench.raw) - base.mean(axis=0)) > WATCHDOG_FORCE:
                end_reason = 'watchdog_force'
            elif bench.state in ('DONE', 'FAILED') and bench.sim_t - bench.transitions[-1][0] > 0.5:
                end_reason = bench.state
            elif bench.sim_t - t_start > trial.get('timeout', TRIAL_TIMEOUT_SIM):
                end_reason = 'watchdog_time'
            elif time.time() - w_start > 4 * trial.get('timeout', TRIAL_TIMEOUT_SIM):
                raise RuntimeError('wall-clock timeout')
        t_end, w_end = bench.sim_t, time.time()
        # controlled stop of everything that could still move the arm
        kill(node)
        node = None
        bench.stop_arm(50)
        bench.recording = False
        bench.relay_on = False
        msg, last = parse_node_log(prefix + '_node.log')
        metrics = compute_metrics(bench, base, t_start, t_end, w_start, w_end, trial, end_reason, msg, pose_err)
    except Exception as e:                       # infrastructure problem -> INVALID, never silently dropped
        err = '%s: %s' % (type(e).__name__, e)
        log(tid, 'HARNESS ERROR', err)
        metrics = {'end_reason': 'harness', 'harness_error': err}
    finally:
        kill(node)
        bench.stop_arm(20)
        bench.recording = False
        bench.relay_on = False
    outcome, reason = cl.classify(metrics)
    exp = trial.get('expected', 'SUCCESS')
    row = {
        'test_id': tid, 'test_category': trial['category'], 'initial_offset_x': trial.get('offset_x', 0.0),
        'initial_offset_y': trial.get('offset_y', 0.0), 'sensor_delay': trial.get('sensor_delay', 0.0),
        'sensor_stiffness': trial['sensor_stiffness'], 'contact_stiffness': 'rigid (not variable)',
        'repetition': trial.get('rep', 0), 'fault': json.dumps(trial.get('fault')) if trial.get('fault') else '',
        'node_params': json.dumps(trial.get('node_params', {})), 'expected': exp,
        'success': int(outcome == cl.SUCCESS), 'outcome': outcome, 'failure_reason': '' if outcome == cl.SUCCESS else reason,
        'test_pass': int(outcome == exp), 'wall_time': round(time.time() - t_wall0, 1),
    }
    row.update({k: v for k, v in metrics.items() if k not in ('harness_error', 'node_message')})
    row['node_message'] = metrics.get('node_message', '')
    with open(prefix + '_result.json', 'w') as f:
        json.dump({'trial': trial, 'row': row}, f, indent=1, default=str)
    if bench.rows:
        with open(prefix + '_trace.csv', 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['t_sim', 't_wall', 'state', 'tip_x', 'tip_y', 'tip_z', 'fz_filtered', 'raw_fx', 'raw_fy', 'raw_fz'])
            w.writerows(bench.rows)
    log('%-26s %-8s %s' % (tid, outcome, reason))
    return row


def compute_metrics(b, base, t0, t1, w0, w1, trial, end_reason, msg, pose_err):
    rows = np.array([(r[0], r[3], r[4], r[5], r[6], r[7], r[8], r[9]) for r in b.rows]) if b.rows else np.zeros((0, 8))
    states = [r[2] for r in b.rows]
    raw = np.array(b.raw_rows) if b.raw_rows else np.zeros((0, 4))
    f0 = base.mean(axis=0) if base is not None else np.zeros(3)
    fmag = np.linalg.norm(raw[:, 1:] - f0, axis=1) if len(raw) else np.zeros(0)
    tt = [x for x in b.transitions if x[0] >= t0 and x[2] != '']
    seq = [x[2] for x in tt]
    def first(s):
        return next((x[0] for x in tt if x[2] == s), None)
    t_contact = first('SEARCH') or first('INSERT')
    t_insert = first('INSERT')
    t_approach = first('APPROACH')
    last = rows[-1] if len(rows) else None
    in_contact = np.array([s in ('SEARCH', 'INSERT') for s in states]) if states else np.zeros(0, bool)
    fz = rows[:, 4] if len(rows) else np.zeros(0)
    srch = np.array([s == 'SEARCH' for s in states]) if states else np.zeros(0, bool)
    ts = rows[:, 0] if len(rows) else np.zeros(0)
    # overshoot: peak |F| in the first 1.5 s after first contact vs the steady value afterwards
    overshoot = None
    if t_contact is not None and len(raw):
        sel = (raw[:, 0] >= t_contact) & (raw[:, 0] <= t_contact + 1.5)
        if sel.any():
            overshoot = float(np.max(np.linalg.norm(raw[sel, 1:] - f0, axis=1)))
    osc = None
    if srch.sum() > 100:
        fs = fz[srch]
        fs = fs[len(fs) // 4:]
        osc = float(np.std(fs - np.convolve(fs, np.ones(25) / 25, mode='same'))) if len(fs) > 50 else None
    gaps = np.diff(raw[:, 0]) if len(raw) > 1 else np.zeros(1)
    m = {
        'end_reason': end_reason, 'last_state': states[-1] if states else '', 'node_message': msg,
        'insertion_time': round(t1 - t0, 2) if end_reason == 'DONE' else None,
        'total_time': round(t1 - t0, 2),
        'time_to_contact': None if t_contact is None else round(t_contact - t0, 2),
        'time_search': None if (t_contact is None or t_insert is None) else round(t_insert - t_contact, 2),
        'time_insert': None if t_insert is None else round(t1 - t_insert, 2),
        'max_force': round(float(fmag.max()), 3) if len(fmag) else None,
        'mean_force': round(float(fmag[len(fmag) - int(in_contact.sum() * len(fmag) / max(1, len(in_contact))):].mean()), 3)
                      if in_contact.any() and len(fmag) else None,
        'force_overshoot_after_contact': None if overshoot is None else round(overshoot, 3),
        'fz_osc_rms_search': None if osc is None else round(osc, 3),
        'final_depth': None if last is None else round(C.PLATE_TOP_Z - float(last[3]), 5),
        'final_dx': None if last is None else round(float(last[1]) - C.HOLE_XY[0], 5),
        'final_dy': None if last is None else round(float(last[2]) - C.HOLE_XY[1], 5),
        'final_state': end_reason if end_reason in ('DONE', 'FAILED') else (states[-1] if states else ''),
        'n_transitions': len(tt), 'state_sequence': '>'.join(seq),
        'rtf': round((t1 - t0) / max(1e-6, w1 - w0), 3), 'pose_error': round(pose_err, 6),
        'max_gap': round(float(gaps.max()), 3), 'fault_active': bool(trial.get('fault')),
        'n_samples': int(len(rows)),
    }
    return m


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--campaign', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--only', default='', help='comma separated groups/categories to run')
    ap.add_argument('--reuse-sim', action='store_true', help='simulation already running (single stiffness)')
    ap.add_argument('--ids', default='', help='comma separated test_id prefixes to run (e.g. E6)')
    ap.add_argument('--launch-extra', default='', help='extra launch arguments, e.g. "sim_sensor:=true"')
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)
    trials = json.load(open(args.campaign))
    if args.only:
        keep = set(args.only.split(','))
        trials = [t for t in trials if t['category'] in keep or t.get('group') in keep]
    if args.ids:
        pre = tuple(args.ids.split(','))
        trials = [t for t in trials if t['test_id'].startswith(pre)]
    results_csv = os.path.join(args.out, 'results.csv')
    done = set()
    if os.path.exists(results_csv):
        done = {r['test_id'] for r in csv.DictReader(open(results_csv)) if r['outcome'] != 'INVALID'}   # INVALID trials are repeated
    trials = [t for t in trials if t['test_id'] not in done]
    log('%d trials to run' % len(trials))
    rclpy.init()
    bench = Bench()
    urdf = rigid_urdf()
    rows_all = []
    for stiff in sorted({t['sensor_stiffness'] for t in trials}):
        group = [t for t in trials if t['sensor_stiffness'] == stiff]
        sim = Sim(args.out, stiff, extra=args.launch_extra.split())
        try:
            if not args.reuse_sim:
                sim.start(bench)
            for t in group:
                row = run_trial(bench, t, args.out, urdf)
                new = not os.path.exists(results_csv)
                with open(results_csv, 'a', newline='') as f:
                    w = csv.DictWriter(f, fieldnames=FIELDS, extrasaction='ignore')
                    if new:
                        w.writeheader()
                    w.writerow(row)
        finally:
            bench.stop_arm(30)
            if not args.reuse_sim:
                sim.stop()
    rclpy.shutdown()


FIELDS = ['test_id', 'test_category', 'repetition', 'initial_offset_x', 'initial_offset_y', 'sensor_delay',
          'sensor_stiffness', 'contact_stiffness', 'fault', 'node_params', 'expected', 'outcome', 'success',
          'test_pass', 'failure_reason', 'insertion_time', 'total_time', 'time_to_contact', 'time_search',
          'time_insert', 'max_force', 'mean_force', 'force_overshoot_after_contact', 'fz_osc_rms_search',
          'final_depth', 'final_dx', 'final_dy', 'final_state', 'n_transitions', 'state_sequence', 'rtf',
          'pose_error', 'max_gap', 'n_samples', 'node_message', 'wall_time']

if __name__ == '__main__':
    main()
