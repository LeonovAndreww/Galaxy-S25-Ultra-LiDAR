"""Rotation conversions shared by the ARCore and COLMAP paths."""

import numpy as np


def rotation(q):
    x, y, z, w = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def quaternion(r):
    """Rotation matrix to (x, y, z, w), pivoting on the largest component.

    At 180 degrees the skew terms vanish; relative signs then come from the
    symmetric off-diagonal terms, not from independent signed square roots.
    """
    xx, yy, zz = r[0, 0], r[1, 1], r[2, 2]
    m = np.array([1 + xx - yy - zz, 1 - xx + yy - zz,
                  1 - xx - yy + zz, 1 + xx + yy + zz])
    i = int(m.argmax())
    if i == 0:
        q = [m[0], r[0, 1] + r[1, 0], r[0, 2] + r[2, 0], r[2, 1] - r[1, 2]]
    elif i == 1:
        q = [r[0, 1] + r[1, 0], m[1], r[1, 2] + r[2, 1], r[0, 2] - r[2, 0]]
    elif i == 2:
        q = [r[0, 2] + r[2, 0], r[1, 2] + r[2, 1], m[2], r[1, 0] - r[0, 1]]
    else:
        q = [r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1], m[3]]
    q = np.array(q)
    return q / np.linalg.norm(q)
