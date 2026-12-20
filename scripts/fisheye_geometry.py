"""Invertible central branch of the OPENCV_FISHEYE angular polynomial."""
from functools import lru_cache
import numpy as np


@lru_cache(maxsize=32)
def _theta_limit(distortion):
    coefficients = np.array([1.0, 3*distortion[0], 5*distortion[1],
                             7*distortion[2], 9*distortion[3]])
    roots = np.polynomial.polynomial.polyroots(coefficients)
    positive = [r.real for r in roots if abs(r.imag) < 1e-9 and 0 < r.real <= np.pi**2]
    return float(np.sqrt(min(positive))) if positive else float(np.pi)


def theta_limit(params):
    return _theta_limit(tuple(np.asarray(params, dtype=float)[4:8]))


def radius(theta, params):
    t = theta * theta
    return theta * (1 + t * (params[4] + t * (params[5] + t * (params[6] + t * params[7]))))


def unproject_pixels(uv, params):
    """Accept (..., 2) pixels; invalid pixels produce NaN rays."""
    uv = np.asarray(uv, dtype=float)
    p = np.asarray(params, dtype=float)
    if p.shape != (8,) or not np.all(np.isfinite(p)) or np.any(p[:2] <= 0):
        return np.full(uv.shape[:-1] + (3,), np.nan)
    xy = (uv - p[2:4]) / p[:2]
    rd = np.linalg.norm(xy, axis=-1)
    limit = theta_limit(p) - 1e-8
    valid = np.isfinite(rd) & (rd < radius(limit, p))
    lo, hi = np.zeros_like(rd), np.full_like(rd, limit)
    # Bisection is deterministic even for pixels close to a fold.
    for _ in range(55):
        mid = (lo + hi) * .5
        below = radius(mid, p) < rd
        lo = np.where(below, mid, lo)
        hi = np.where(below, hi, mid)
    theta = (lo + hi) * .5
    scale = np.divide(np.sin(theta), rd, out=np.ones_like(rd), where=rd > 0)
    rays = np.concatenate((xy * scale[..., None], np.cos(theta)[..., None]), axis=-1)
    return np.where(valid[..., None], rays, np.nan)


def project_points(points, params):
    points = np.asarray(points, dtype=float)
    p = np.asarray(params, dtype=float)
    if p.shape != (8,) or not np.all(np.isfinite(p)) or np.any(p[:2] <= 0):
        return np.full(points.shape[:-1] + (2,), np.nan)
    r = np.linalg.norm(points[..., :2], axis=-1)
    theta = np.arctan2(r, points[..., 2])
    valid = (np.all(np.isfinite(points), axis=-1) &
             (np.linalg.norm(points, axis=-1) > 1e-12) &
             (theta < theta_limit(p) - 1e-4))
    scale = np.divide(radius(theta, p), r, out=np.zeros_like(r), where=r > 0)
    uv = points[..., :2] * scale[..., None] * p[:2] + p[2:4]
    return np.where(valid[..., None], uv, np.nan)
