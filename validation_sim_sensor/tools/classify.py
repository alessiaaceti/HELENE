"""Objective classification of a trial from measured quantities (no ROS imports)."""
import math

SUCCESS, FAILURE, ABORTED, INVALID = 'SUCCESS', 'FAILURE', 'ABORTED', 'INVALID'
MIN_DEPTH = 0.0035        # m below the plate top for a successful insertion
HOLE_HALF = 0.005
MIN_RTF = 0.9
MAX_POSE_ERR = 0.0005     # m, start pose error
MAX_GAP = 0.3             # s, hole in the force samples (outside injected faults)
SAFE_REASONS = ('abort:', 'force sensor timeout')


def classify(m):
    """m: dict with end_reason, node_message, final_depth, final_dx, final_dy, rtf, pose_error, max_gap,
    fault_active (bool), harness_error (str or None). Returns (outcome, reason)."""
    if m.get('harness_error'):
        return INVALID, 'harness: ' + m['harness_error']
    if m.get('n_samples') is not None and m['n_samples'] < 50:
        return INVALID, 'too few samples (%d)' % m['n_samples']
    if m.get('rtf') is not None and m['rtf'] < MIN_RTF:
        return INVALID, 'real-time factor %.2f < %.2f' % (m['rtf'], MIN_RTF)
    if m.get('pose_error') is not None and m['pose_error'] > MAX_POSE_ERR:
        return INVALID, 'start pose error %.2f mm' % (1e3 * m['pose_error'])
    if m.get('max_gap') is not None and m['max_gap'] > MAX_GAP and not m.get('fault_active'):
        return INVALID, 'force data gap %.2f s' % m['max_gap']
    end = m['end_reason']
    msg = (m.get('node_message') or '').strip()
    if end == 'DONE':
        d = m.get('final_depth')
        inside = (abs(m.get('final_dx', 9)) <= HOLE_HALF and abs(m.get('final_dy', 9)) <= HOLE_HALF)
        if d is not None and d >= MIN_DEPTH and inside:
            return SUCCESS, msg or 'inserted'
        return FAILURE, 'DONE but final conditions not met (depth %s mm, inside hole %s)' % (
            None if d is None else round(1e3 * d, 2), inside)
    if end == 'FAILED':
        if msg.startswith(SAFE_REASONS):
            return ABORTED, msg
        return FAILURE, msg or 'FAILED (no message)'
    if end == 'watchdog_force':
        return FAILURE, 'UNSAFE: force watchdog tripped, controller did not stop'
    if end == 'watchdog_depth':
        return FAILURE, 'UNSAFE: tool went deeper than allowed without a controller stop'
    if end == 'watchdog_time':
        return FAILURE, 'timeout: controller still running (state %s)' % (m.get('last_state'),)
    return INVALID, 'unknown end reason %r' % end
