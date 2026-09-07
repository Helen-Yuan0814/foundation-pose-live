"""Short-horizon motion prediction; never an independently publishable pose."""

import numpy as np

from .transforms import matrix_to_quaternion_xyzw


def predict_pose(previous, current, timestamp_ns, max_horizon_sec=0.5):
    """Extrapolate two measured poses, bounded in time and sample ratio.

    Return None when no recent motion reference exists. Callers must not turn
    an unavailable prediction into an unbounded source-switch allowance.
    """
    if previous is None or current is None:
        return None
    dt = (current["timestamp_ns"] - previous["timestamp_ns"]) / 1e9
    ahead = (timestamp_ns - current["timestamp_ns"]) / 1e9
    if not 0 < dt <= max_horizon_sec or not 0 <= ahead <= max_horizon_sec:
        return None
    ratio = ahead / dt
    if ratio > 2.0:
        return None
    position = current["position"] + ratio * (current["position"] - previous["position"])
    relative = previous["rotation"].T @ current["rotation"]
    q = matrix_to_quaternion_xyzw(relative)
    if q[3] < 0:
        q = -q
    norm = np.linalg.norm(q[:3])
    delta = np.eye(3)
    if norm > 1e-10:
        x, y, z = q[:3] / norm
        skew = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
        angle = 2 * np.arctan2(norm, q[3]) * ratio
        delta += np.sin(angle) * skew + (1 - np.cos(angle)) * (skew @ skew)
    return position, current["rotation"] @ delta
