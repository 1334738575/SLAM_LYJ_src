#!/usr/bin/env python3
"""Generate a textured rectangular-box stereo fisheye dataset for mainMultiFish."""

from __future__ import annotations

import argparse
from pathlib import Path

import cv2
import numpy as np
from fisheye_geometry import unproject_pixels


def _is_number(value: str) -> bool:
    try:
        float(value)
        return True
    except ValueError:
        return False


def pose(tx: float, ty: float, tz: float = 0.0) -> np.ndarray:
    out = np.eye(4, dtype=np.float64)
    out[:3, 3] = (tx, ty, tz)
    return out


def render_box(size: int, params: np.ndarray, tcw: np.ndarray,
               half: tuple[float, float, float], z_center: float) -> np.ndarray:
    fx, fy, cx, cy, k1, k2, k3, k4 = params
    hx, hy, hz = half
    yy, xx = np.indices((size, size), dtype=np.float64)
    rays_c = unproject_pixels(np.stack((xx, yy), axis=-1), params)
    R = tcw[:3, :3]
    t = tcw[:3, 3]
    Rcw = R
    C = -Rcw.T @ t
    rays_w = rays_c @ Rcw
    image = np.full((size, size, 3), 18, dtype=np.uint8)
    best = np.full((size, size), np.inf, dtype=np.float64)
    hit = np.zeros((size, size, 3), dtype=np.float64)
    face = np.full((size, size), -1, dtype=np.int8)
    faces = ((2, z_center + hz, 0), (2, z_center - hz, 1), (0, hx, 2), (0, -hx, 3),
             (1, hy, 4), (1, -hy, 5))
    bounds = ((-hx, hx), (-hy, hy), (z_center - hz, z_center + hz))
    for axis, value, face_id in faces:
        denom = rays_w[..., axis]
        tau = np.divide(value - C[axis], denom, out=np.full_like(denom, np.inf), where=np.abs(denom) > 1e-9)
        p = C + tau[..., None] * rays_w
        valid = (tau > 0) & np.isfinite(tau)
        for other in range(3):
            if other != axis:
                valid &= (p[..., other] >= bounds[other][0]) & (p[..., other] <= bounds[other][1])
        valid &= tau < best
        best[valid] = tau[valid]
        hit[valid] = p[valid]
        face[valid] = face_id
    valid = np.isfinite(best)
    p = hit
    # Deterministic face textures: checkerboard, fine stripes, and labels.
    u = np.zeros((size, size), dtype=np.float64)
    v = np.zeros((size, size), dtype=np.float64)
    front = face == 0
    back = face == 1
    left = face == 2
    right = face == 3
    top = face == 4
    bottom = face == 5
    u[front | back] = p[..., 0][front | back]
    v[front | back] = p[..., 1][front | back]
    u[left | right] = p[..., 2][left | right]
    v[left | right] = p[..., 1][left | right]
    u[top | bottom] = p[..., 0][top | bottom]
    v[top | bottom] = p[..., 2][top | bottom]
    checker = ((np.floor((u + 3.0) * 5.0) + np.floor((v + 3.0) * 5.0)) % 2).astype(np.float64)
    # World-coordinate hashed texture: every surface patch has a stable,
    # largely unique appearance across frames, avoiding the repeated checker
    # ambiguities that can make SIFT connect unrelated points.
    noise0 = np.mod(np.sin(u * 19.173 + v * 47.297 + 0.31) * 43758.5453, 1.0)
    noise1 = np.mod(np.sin(u * 61.731 - v * 13.417 + 1.73) * 24634.6345, 1.0)
    noise2 = np.mod(np.sin(u * 7.117 + v * 83.911 + 3.19) * 15973.2451, 1.0)
    base = 25.0 + 180.0 * (0.25 * checker + 0.75 * noise0)
    colors = np.stack((base * (0.55 + 0.45 * noise1),
                       base * (0.70 + 0.30 * noise2),
                       base * (0.75 + 0.25 * noise0)), axis=-1)
    colors += 18.0 * np.stack((np.sin(u * 8.0), np.sin(v * 7.0), np.sin((u + v) * 5.0)), axis=-1)
    colors = np.clip(colors, 0, 255).astype(np.uint8)
    image[valid] = colors[valid]
    # Add face boundary lines to provide stable, distinctive keypoints.
    eps = 0.018
    edge = valid & (
        (((face != 2) & (face != 3)) & (np.abs(np.abs(p[..., 0]) - hx) < eps)) |
        (((face != 4) & (face != 5)) & (np.abs(np.abs(p[..., 1]) - hy) < eps)) |
        (((face != 0) & (face != 1)) & (np.abs(np.abs(p[..., 2] - z_center) - hz) < eps))
    )
    image[edge] = (20, 20, 20)
    return image


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--size", type=int, default=0,
                        help="image size; defaults to 2*cx from the calibration")
    parser.add_argument("--frames", type=int, default=2)
    parser.add_argument("--camera-root", type=Path,
                        help="dataset/cams directory containing cam_0.txt and cam_1.txt")
    parser.add_argument("--motion-x", type=float, default=0.012,
                        help="per-frame camera translation in world x")
    parser.add_argument("--motion-y", type=float, default=0.004,
                        help="per-frame camera translation in world y")
    parser.add_argument("--jpeg-quality", type=int, default=95)
    parser.add_argument("--render-scale", type=float, default=0.5,
                        help="internal render scale before resizing to calibrated image size")
    args = parser.parse_args()
    root = args.output.resolve()
    (root / "images/cam0").mkdir(parents=True, exist_ok=True)
    (root / "images/cam1").mkdir(parents=True, exist_ok=True)
    (root / "Tcws").mkdir(parents=True, exist_ok=True)
    def read_params(path: Path) -> np.ndarray:
        values = []
        for line in path.read_text(encoding="ascii").splitlines():
            values.extend(float(v) for v in line.replace("=", " ").split()
                          if _is_number(v))
        if len(values) < 8:
            raise ValueError(f"expected 8 camera parameters in {path}")
        return np.asarray(values[-8:], dtype=np.float64)

    def read_tlr(path: Path) -> np.ndarray:
        values = [float(v) for v in path.read_text(encoding="ascii").split()]
        if len(values) < 12:
            raise ValueError(f"expected 12 Tlr values in {path}")
        out = np.eye(4, dtype=np.float64)
        out[:3, :3] = np.asarray(values[:9]).reshape(3, 3)
        out[:3, 3] = values[9:12]
        return out

    if args.camera_root:
        params_left = read_params(args.camera_root / "cam_0.txt")
        params_right = read_params(args.camera_root / "cam_1.txt")
        tlr = read_tlr(args.camera_root.parent / "Tlr.txt")
        native_size = int(round(2 * params_left[2]))
        size = args.size or native_size
        if size != native_size:
            image_scale = size / native_size
            params_left[:4] *= image_scale
            params_right[:4] *= image_scale
    else:
        size = args.size or 1200
        params_left = np.array([430.0, 430.0, size / 2, size / 2, 0.015, -0.004, 0.001, -0.0002], dtype=np.float64)
        params_right = params_left.copy()
        tlr = pose(-0.32, 0.0, 0.0)
    # A wide box keeps both back-to-back cameras seeing textured surfaces over
    # the full 200-frame motion while preserving a useful stereo baseline.
    half = (1.8, 1.2, 1.0)  # side lengths 3.6 x 2.4 x 2.0
    render_scale = min(max(args.render_scale, 0.25), 1.0)
    render_size = max(256, int(round(size * render_scale)))
    render_left = params_left.copy()
    render_right = params_right.copy()
    render_left[:4] *= render_scale
    render_right[:4] *= render_scale
    # The supplied rig is back-to-back (Tlr rotates roughly 180 degrees
    # around Y), so place the box around the rig origin: each camera sees an
    # opposite face of the same object.
    z_center = 0.0
    with (root / "Tlr.txt").open("w", encoding="ascii", newline="\n") as handle:
        for row in tlr[:3, :3]:
            handle.write(" ".join(f"{v:.17g}" for v in row) + "\n")
        handle.write(" ".join(f"{v:.17g}" for v in tlr[:3, 3]) + "\n")
    np.savetxt(root / "cams_tmp.txt", params_left, fmt="%.17g")
    (root / "cams").mkdir(exist_ok=True)
    for name, params in (("cam_0.txt", params_left), ("cam_1.txt", params_right)):
        (root / "cams" / name).write_text(
            "model = fisheye\nparams = " + " ".join(f"{v:.17g}" for v in params) + "\n",
            encoding="ascii")
    # World box is in front of the cameras (z=3.2..4.24).
    for frame in range(args.frames):
        # Small lateral motion supplies temporal baseline as well as stereo.
        tcw_left = pose(-args.motion_x * frame, args.motion_y * frame, 0.0)
        np.savetxt(root / "Tcws" / f"tcw_{frame}.txt", tcw_left[:3], fmt="%.17g")
        tcw_right = np.linalg.inv(tlr) @ tcw_left
        left = render_box(render_size, render_left, tcw_left, half, z_center)
        right = render_box(render_size, render_right, tcw_right, half, z_center)
        if render_size != size:
            left = cv2.resize(left, (size, size), interpolation=cv2.INTER_LINEAR)
            right = cv2.resize(right, (size, size), interpolation=cv2.INTER_LINEAR)
        filename = f"frame_{frame + 1:04d}.jpg"
        cv2.imwrite(str(root / "images/cam0" / filename), left,
                    [cv2.IMWRITE_JPEG_QUALITY, args.jpeg_quality])
        cv2.imwrite(str(root / "images/cam1" / filename), right,
                    [cv2.IMWRITE_JPEG_QUALITY, args.jpeg_quality])
    # Surface samples are used by the evaluator to measure agreement.
    rng = np.random.default_rng(7)
    samples = []
    for axis, value in ((0, -half[0]), (0, half[0]), (1, -half[1]), (1, half[1]),
                        (2, z_center - half[2]), (2, z_center + half[2])):
        for _ in range(1200):
            p = rng.uniform(-np.array(half), np.array(half))
            p[axis] = value
            if axis != 2: p[2] += z_center
            else: p[:2] += 0
            samples.append(p)
    np.savetxt(root / "box_surface_points.txt", np.asarray(samples), fmt="%.9g", header="x y z")
    (root / "dataset_info.txt").write_text(
        f"synthetic rectangular box\nbox side lengths = {2*half[0]:g} {2*half[1]:g} {2*half[2]:g}\n"
        f"image size = {size}\nframes = {args.frames}\n", encoding="ascii")
    print(f"generated {args.frames} stereo frames in {root}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
