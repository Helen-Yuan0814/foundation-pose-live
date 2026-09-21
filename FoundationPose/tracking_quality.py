"""CPU-testable visibility checks and transactional local tracking recovery."""

import numpy as np


class InsufficientRegistrationDepth(RuntimeError):
    """Registration has no measured depth support; no pose was initialized."""


def registration_depth_count(depth, mask):
    depth, mask = np.asarray(depth), np.asarray(mask)
    if depth.shape != mask.shape:
        raise ValueError("Registration mask and depth dimensions differ")
    return int(np.count_nonzero((mask > 0) & np.isfinite(depth) & (depth >= 0.1)))


def depth_support(rendered, observed, tolerance_m=0.025):
    """Check measured depth against the model, without treating holes as matches.

    This detects missing support/large occlusions, not object identity. A similar
    surface can still pass; it is not a replacement for registration or masks.
    """
    rendered = np.asarray(rendered)
    observed = np.asarray(observed)
    if rendered.shape != observed.shape:
        raise ValueError("rendered and observed depth must have the same shape")
    silhouette = np.isfinite(rendered) & (rendered > 0)
    visible = silhouette & np.isfinite(observed) & (observed > 0)
    total = int(silhouette.sum())
    count = int(visible.sum())
    if total < 20 or count < max(20, total * 0.2):
        return False, "insufficient_depth_support"
    error = observed[visible] - rendered[visible]
    if np.mean(error < -tolerance_m) > 0.65:
        return False, "object_occluded"
    if np.mean(np.abs(error) <= tolerance_m) < 0.25:
        return False, "depth_model_mismatch"
    return True, None


def validated_track(estimator, validator, track_args, check_visual, iterations):
    """Retry from the last accepted seed, never from a rejected candidate."""
    original = estimator.pose_last.clone()
    accepted = validator.last_accepted_pose
    accepted = None if accepted is None else accepted.copy()
    reason = "tracking_exception"
    for count in (iterations, max(4, iterations + 2)):
        estimator.pose_last = original.clone()
        validator.last_accepted_pose = None if accepted is None else accepted.copy()
        try:
            candidate = estimator.track_one(**track_args, iteration=count)
            valid, reason = check_visual()
            if valid:
                valid, reason = validator.validate(candidate)
            if valid:
                return candidate, None
        except Exception as error:
            reason = f"tracking_exception:{type(error).__name__}:{error}"
        # Extra refinement cannot see through occlusion or missing depth.
        if reason in ("object_occluded", "insufficient_depth_support"):
            break
    estimator.pose_last = original
    validator.last_accepted_pose = accepted
    return None, reason
