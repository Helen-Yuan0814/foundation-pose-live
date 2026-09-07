"""Pure pose-fusion helpers shared by the ROS receiver and unit tests."""

import numpy as np

from .transforms import quaternion_xyzw_to_matrix, rotation_distance_degrees


def pose_disagreement(first, second):
    """Return translation metres and rotation degrees between two poses."""
    first_position, first_quaternion = first
    second_position, second_quaternion = second
    translation = float(
        np.linalg.norm(
            np.asarray(first_position, dtype=np.float64)
            - np.asarray(second_position, dtype=np.float64)
        )
    )
    rotation = rotation_distance_degrees(
        quaternion_xyzw_to_matrix(first_quaternion),
        quaternion_xyzw_to_matrix(second_quaternion),
    )
    return translation, rotation


def weighted_quaternion_average(quaternions, weights):
    """Average xyzw quaternions using the sign-invariant Markley method."""
    quaternions = np.asarray(quaternions, dtype=np.float64).reshape(-1, 4)
    weights = np.asarray(weights, dtype=np.float64).reshape(-1)
    if len(quaternions) != len(weights) or not len(quaternions):
        raise ValueError("quaternions and weights must have the same non-zero length")
    norms = np.linalg.norm(quaternions, axis=1)
    if np.any(~np.isfinite(norms)) or np.any(norms < 1e-12):
        raise ValueError("quaternions must be finite and non-zero")
    if np.any(~np.isfinite(weights)) or np.any(weights <= 0.0):
        raise ValueError("weights must be finite and positive")
    normalized = quaternions / norms[:, None]
    accumulator = np.einsum("i,ij,ik->jk", weights, normalized, normalized)
    _, eigenvectors = np.linalg.eigh(accumulator)
    average = eigenvectors[:, -1]
    if np.dot(average, normalized[0]) < 0.0:
        average = -average
    return average / np.linalg.norm(average)


def weighted_pose_average(poses, weights):
    """Return the weighted average of (position, xyzw quaternion) poses."""
    if len(poses) != len(weights) or not poses:
        raise ValueError("poses and weights must have the same non-zero length")
    weights = np.asarray(weights, dtype=np.float64)
    weights = weights / weights.sum()
    positions = np.asarray([pose[0] for pose in poses], dtype=np.float64)
    quaternions = [pose[1] for pose in poses]
    return (
        np.average(positions, axis=0, weights=weights),
        weighted_quaternion_average(quaternions, weights),
    )


def stability_weight(stability_score, weight_floor=0.05):
    """Convert a non-negative jitter score into a bounded positive weight."""
    score = max(0.0, float(stability_score))
    floor = float(weight_floor)
    if floor <= 0.0:
        raise ValueError("weight_floor must be positive")
    return 1.0 / (floor + score)


def prioritize_trusted_source(candidates, trusted_source, has_reference):
    """Prefer a trusted source and require it to establish the first pose."""
    candidates = list(candidates)
    trusted_source = str(trusted_source).strip()
    if not trusted_source:
        return candidates
    if trusted_source in candidates:
        return [trusted_source]
    if not has_reference:
        return []
    return candidates


def select_or_fuse_candidates(
    candidates,
    translation_agreement_m,
    rotation_agreement_deg,
    weight_floor=0.05,
):
    """Select the most stable pose, averaging other sources that agree with it.

    ``candidates`` maps a source name to a mapping containing ``position``,
    ``quaternion``, and a non-negative ``stability_score``. The return value is
    ``(position, quaternion, source_label, disagreements)``.
    """
    if not candidates:
        raise ValueError("at least one pose candidate is required")
    ordered = sorted(
        candidates,
        key=lambda source: (float(candidates[source]["stability_score"]), source),
    )
    best_source = ordered[0]
    best = candidates[best_source]
    agreeing = [best_source]
    disagreements = []
    for source in ordered[1:]:
        candidate = candidates[source]
        translation, rotation = pose_disagreement(
            (best["position"], best["quaternion"]),
            (candidate["position"], candidate["quaternion"]),
        )
        if (
            translation <= float(translation_agreement_m)
            and rotation <= float(rotation_agreement_deg)
        ):
            agreeing.append(source)
        else:
            disagreements.append((best_source, source, translation, rotation))

    if len(agreeing) == 1:
        return (
            np.asarray(best["position"], dtype=np.float64),
            np.asarray(best["quaternion"], dtype=np.float64),
            best_source,
            disagreements,
        )
    poses = [
        (candidates[source]["position"], candidates[source]["quaternion"])
        for source in agreeing
    ]
    weights = [
        stability_weight(candidates[source]["stability_score"], weight_floor)
        for source in agreeing
    ]
    position, quaternion = weighted_pose_average(poses, weights)
    return position, quaternion, "fused:" + "+".join(agreeing), disagreements
