"""Estimate one conservative ARCore depth correction from saved ToF frames."""

import numpy as np


def depth_scale(frames):
    """Replay the capture's ToF quality gates and use its latest stable estimate.

    RawScan logs even rejected ToF frames. Like Android, require agreement within
    each frame and sufficient individual samples before changing the metric scale.
    Unlike incremental fusion, the offline passes use one scale for the whole scan.
    """
    accepted = []
    for tof, arcore in frames:
        valid = np.isfinite(tof) & np.isfinite(arcore) & (tof > 0.1) & (arcore > 0.1)
        ratios = np.sort(tof[valid] / arcore[valid])
        n = len(ratios)
        if n >= 8 and ratios[3 * n // 4] <= 1.08 * ratios[n // 4]:
            ordered = tof[valid] / arcore[valid]
            accepted.extend(ordered[(ordered >= 0.6) & (ordered <= 1.6)])
    window = np.array(accepted[-1500:])
    if len(window) < 200:
        return 1.0
    return float(np.clip(np.partition(window, len(window) // 2)[len(window) // 2], 0.93, 1.07))
