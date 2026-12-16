"""Frames: local/world and arena Z-up, body FLU, camera optical RDF."""
import math
import numpy as np


def vec(x, n=3):
    a = np.asarray(x, dtype=float)
    if a.shape != (n,) or not np.isfinite(a).all():
        raise ValueError(f'finite vector[{n}] required')
    return a


def rotation(x):
    a = np.asarray(x, dtype=float)
    if (a.shape != (3, 3) or not np.isfinite(a).all()
            or not np.allclose(a.T @ a, np.eye(3), atol=1e-5)
            or not np.isclose(np.linalg.det(a), 1, atol=1e-5)):
        raise ValueError('proper rotation matrix required')
    return a


def quat(q):
    q = vec(q, 4)
    if not .9 <= np.linalg.norm(q) <= 1.1:
        raise ValueError('invalid quaternion norm')
    x, y, z, w = q / np.linalg.norm(q)
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def rz(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.]])


def wrap(x):
    return math.atan2(math.sin(x), math.cos(x))


def limit(v, maximum):
    v = vec(v)
    return v * min(1., maximum / max(float(np.linalg.norm(v)), 1e-12))
