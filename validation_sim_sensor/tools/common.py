"""Shared constants and kinematics for the insertion validation campaign.

Kinematics: numeric forward kinematics of the HELENE arm from hw_description/urdf (joint origins copied
from helene_hw.urdf.xacro; verified against TF in harness.py before every trial), plus a small IK used
only to build start poses.
"""
import json
import os

import numpy as np

HOLE_XY = (0.30, 0.0)        # centre of the hole in base_link [m]
PLATE_TOP_Z = 0.05           # plate top [m]
HOLE_HALF = 0.005            # half width of the square hole [m]
TOOL_TIP = 0.06              # tool length beyond axis_6 [m]
START_TIP_Z = 0.062          # start height of the tool tip [m] (12 mm above the plate)
JOINTS = ['q1', 'q2', 'q3', 'q4', 'q5', 'q6']
LIMITS = [(-2.79, 2.79), (-1.83, 1.83), (0.0, 2.7925), (-2.9, 2.9), (-2.7, 2.7), (-3.141, 3.141)]
Q_HINT = np.array([0.0051, 0.8068, 1.445, 0.0005, 0.8904, -1.1589])   # known good start (2 mm off axis)


def _rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    T = np.eye(4)
    T[:3, :3] = [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                 [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                 [-sp, cp * sr, cp * cr]]
    return T


def _tr(x, y, z):
    T = np.eye(4)
    T[:3, 3] = [x, y, z]
    return T


def _rz(q):
    T = np.eye(4)
    c, s = np.cos(q), np.sin(q)
    T[:2, :2] = [[c, -s], [s, c]]
    return T


_J = [_tr(0, 0, 0), _tr(.02, 0, .145) @ _rpy(-1.571, 0, 0), _tr(0, -.2, 0) @ _rpy(0, 0, 3.141),
      _rpy(-1.571, 0, 0), _tr(0, 0, .177) @ _rpy(1.571, 0, 0), _rpy(-1.571, 0, 0)]


def fk(q, tip=0.05 + TOOL_TIP):
    """Pose of the tool tip (axis_6 origin + `tip - 0.05` along the tool z axis, q7 fixed)."""
    T = np.eye(4)
    for j, qi in zip(_J, q):
        T = T @ j @ _rz(qi)
    return T @ _tr(0, 0, tip)


def tip_position(q):
    return fk(q)[:3, 3]


def jacobian_pos(q, eps=1e-6):
    p0 = tip_position(q)
    J = np.zeros((3, 6))
    for i in range(6):
        dq = np.array(q, float)
        dq[i] += eps
        J[:, i] = (tip_position(dq) - p0) / eps
    return J


def solve_ik(p, q0=Q_HINT):
    """Tool pointing straight down at position p (least squares, bounded)."""
    from scipy.optimize import least_squares
    best = None
    rng = np.random.default_rng(0)
    for k in range(60):
        x0 = np.array(q0, float) if k == 0 else np.array([rng.uniform(*l) for l in LIMITS])

        def res(q):
            T = fk(q)
            return np.r_[T[:3, 3] - p, 0.3 * (T[:3, 2] - np.array([0, 0, -1.0]))]
        r = least_squares(res, x0, bounds=([l[0] for l in LIMITS], [l[1] for l in LIMITS]))
        if best is None or r.cost < best.cost:
            best = r
        if best.cost < 1e-14 and k == 0:
            break
    return best.x, best.cost


def start_pose(ox, oy, cache='poses.json'):
    """Joint configuration for a tool tip at the hole centre + (ox, oy), 12 mm above the plate."""
    path = os.path.join(os.path.dirname(os.path.abspath(__file__)), cache)
    data = json.load(open(path)) if os.path.exists(path) else {}
    key = '%.5f,%.5f' % (ox, oy)
    if key not in data:
        q, cost = solve_ik(np.array([HOLE_XY[0] + ox, HOLE_XY[1] + oy, START_TIP_Z]))
        if cost > 1e-9:
            raise RuntimeError('IK failed for %s (cost %g)' % (key, cost))
        data[key] = [float(x) for x in q]
        json.dump(data, open(path, 'w'), indent=1)
    return np.array(data[key])
