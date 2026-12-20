"""Align reconstructed poses/points to a prior pose sequence with a Sim(3).

The pose convention is world-to-camera: p_c = R_cw p_w + t_cw.  The fitted
world transform maps reconstructed coordinates into the prior world frame:
p_prior = scale * R * p_reconstruction + t.
"""

from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np


def read_pose(path: Path) -> tuple[np.ndarray, np.ndarray]:
    text = path.read_text()
    values = np.fromstring(text, sep=" ")
    if values.size < 12:
        raise ValueError(f"pose has fewer than 12 values: {path}")
    # Supports both 3x4 and the repository's 3 rotation rows + 3 translation rows.
    lines = []
    for line in text.splitlines():
        row = np.fromstring(line, sep=" ")
        if row.size:
            lines.append(row)
    if len(lines) >= 6 and all(row.size >= 3 for row in lines[:3]):
        r = np.vstack([lines[0][:3], lines[1][:3], lines[2][:3]])
        t = np.array([lines[3][0], lines[4][0], lines[5][0]], dtype=float)
        return r, t
    vals = values[:12].reshape(3, 4)
    return vals[:, :3], vals[:, 3]


def camera_center(r: np.ndarray, t: np.ndarray) -> np.ndarray:
    return -r.T @ t


def fit_sim3(source: np.ndarray, target: np.ndarray) -> tuple[float, np.ndarray, np.ndarray]:
    mean_source = source.mean(axis=0)
    mean_target = target.mean(axis=0)
    x = source - mean_source
    y = target - mean_target
    cov = y.T @ x
    u, _, vt = np.linalg.svd(cov)
    d = np.eye(3)
    if np.linalg.det(u @ vt) < 0:
        d[2, 2] = -1.0
    rotation = u @ d @ vt
    denom = np.sum(x * x)
    scale = np.sum(y * (x @ rotation.T)) / denom
    translation = mean_target - scale * (rotation @ mean_source)
    return float(scale), rotation, translation


def fit_pose_sim3(
    source_centers: np.ndarray,
    target_centers: np.ndarray,
    source_rotations: np.ndarray,
    target_rotations: np.ndarray,
) -> tuple[float, np.ndarray, np.ndarray]:
    # R_target = R_source * R_world.T, so every pose independently measures
    # R_world = R_target.T * R_source. Averaging those rotations also resolves
    # the weak roll ambiguity of an almost straight camera-center trajectory.
    rotation_sum = np.zeros((3, 3), dtype=float)
    for source_rotation, target_rotation in zip(source_rotations, target_rotations):
        rotation_sum += target_rotation.T @ source_rotation
    u, _, vt = np.linalg.svd(rotation_sum)
    d = np.eye(3)
    if np.linalg.det(u @ vt) < 0:
        d[2, 2] = -1.0
    rotation = u @ d @ vt

    mean_source = source_centers.mean(axis=0)
    mean_target = target_centers.mean(axis=0)
    x = source_centers - mean_source
    y = target_centers - mean_target
    rotated_x = x @ rotation.T
    denominator = np.sum(rotated_x * rotated_x)
    scale = np.sum(y * rotated_x) / denominator
    translation = mean_target - scale * (rotation @ mean_source)
    return float(scale), rotation, translation


def transform_pose(r: np.ndarray, t: np.ndarray, scale: float,
                   rotation: np.ndarray, translation: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    r_out = r @ rotation.T
    t_out = scale * t - r_out @ translation
    return r_out, t_out


def read_ply(path: Path) -> tuple[list[str], np.ndarray, np.ndarray]:
    lines = path.read_text().splitlines()
    end = lines.index("end_header")
    header = lines[: end + 1]
    points = []
    colors = []
    for line in lines[end + 1 :]:
        fields = line.split()
        if len(fields) < 6:
            continue
        points.append([float(fields[0]), float(fields[1]), float(fields[2])])
        colors.append([int(fields[3]), int(fields[4]), int(fields[5])])
    return header, np.asarray(points, dtype=float), np.asarray(colors, dtype=int)


def write_ply(path: Path, points: np.ndarray, colors: np.ndarray) -> None:
    with path.open("w", newline="\n") as stream:
        stream.write("ply\nformat ascii 1.0\ncomment Sim3 aligned to prior poses\n")
        stream.write(f"element vertex {len(points)}\n")
        stream.write("property float x\nproperty float y\nproperty float z\n")
        stream.write("property uchar red\nproperty uchar green\nproperty uchar blue\n")
        stream.write("element face 0\nproperty list uchar int vertex_indices\nend_header\n")
        for point, color in zip(points, colors):
            stream.write("%.9g %.9g %.9g %d %d %d\n" %
                         (*point, int(color[0]), int(color[1]), int(color[2])))


def read_ply_sampled(path: Path, max_points: int) -> np.ndarray:
    with path.open() as stream:
        vertex_count = 0
        for line in stream:
            if line.startswith("element vertex "):
                vertex_count = int(line.split()[-1])
            if line.strip() == "end_header":
                break
        stride = max(1, int(np.ceil(vertex_count / max_points)))
        points = []
        for index, line in enumerate(stream):
            if index >= vertex_count:
                break
            if index % stride:
                continue
            fields = line.split()
            if len(fields) >= 3:
                points.append([float(fields[0]), float(fields[1]), float(fields[2])])
    return np.asarray(points, dtype=float)


def write_pose(path: Path, r: np.ndarray, t: np.ndarray) -> None:
    with path.open("w", newline="\n") as stream:
        for row, value in zip(r, t):
            stream.write("%.17g %.17g %.17g %.17g\n" %
                         (row[0], row[1], row[2], value))


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--reconstruction", type=Path, required=True)
    parser.add_argument("--prior", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)

    recon_pose_dir = args.reconstruction / "Tcws"
    prior_pose_dir = args.prior / "Tcws"
    recon_paths = sorted(recon_pose_dir.glob("tcw_*.txt"), key=lambda p: int(p.stem.split("_")[-1]))
    prior_paths = [prior_pose_dir / p.name for p in recon_paths]
    if not recon_paths or not all(path.exists() for path in prior_paths):
        raise FileNotFoundError("matching reconstructed/prior Tcws files are required")

    recon_poses = [read_pose(path) for path in recon_paths]
    prior_poses = [read_pose(path) for path in prior_paths]
    recon_centers = np.asarray([camera_center(r, t) for r, t in recon_poses])
    prior_centers = np.asarray([camera_center(r, t) for r, t in prior_poses])
    recon_rotations = np.asarray([r for r, _ in recon_poses])
    prior_rotations = np.asarray([r for r, _ in prior_poses])
    scale, rotation, translation = fit_pose_sim3(
        recon_centers, prior_centers, recon_rotations, prior_rotations
    )
    aligned_centers = scale * (recon_centers @ rotation.T) + translation
    residuals = np.linalg.norm(aligned_centers - prior_centers, axis=1)

    rotation_errors = []
    aligned_poses = []
    for (r, t), (prior_r, _) in zip(recon_poses, prior_poses):
        r_out, t_out = transform_pose(r, t, scale, rotation, translation)
        aligned_poses.append((r_out, t_out))
        relative_rotation = r_out @ prior_r.T
        cosine = np.clip((np.trace(relative_rotation) - 1.0) * 0.5, -1.0, 1.0)
        rotation_errors.append(np.degrees(np.arccos(cosine)))
    rotation_errors = np.asarray(rotation_errors)

    aligned_pose_dir = args.output / "Tcws_aligned_to_prior"
    aligned_pose_dir.mkdir(exist_ok=True)
    for path, (r_out, t_out) in zip(recon_paths, aligned_poses):
        write_pose(aligned_pose_dir / path.name, r_out, t_out)

    ply_header, points, colors = read_ply(args.reconstruction / "triangulated_points.ply")
    aligned_points = scale * (points @ rotation.T) + translation
    write_ply(args.output / "triangulated_points_aligned_to_prior.ply", aligned_points, colors)

    reference_path = args.reconstruction / "prior_pose_valid_points.ply"
    if reference_path.exists():
        reference_points = read_ply_sampled(reference_path, 150_000)
        overlay_points = np.vstack([aligned_points, reference_points])
        overlay_colors = np.vstack([
            np.tile(np.array([[255, 55, 55]]), (len(aligned_points), 1)),
            np.tile(np.array([[40, 220, 255]]), (len(reference_points), 1)),
        ])
        write_ply(args.output / "comparison_overlay_current_red_prior_cyan.ply",
                  overlay_points, overlay_colors)

    trajectory_points = np.vstack([aligned_centers, prior_centers])
    trajectory_colors = np.vstack([
        np.tile(np.array([[255, 55, 55]]), (len(aligned_centers), 1)),
        np.tile(np.array([[40, 220, 255]]), (len(prior_centers), 1)),
    ])
    write_ply(args.output / "trajectory_overlay_current_red_prior_cyan.ply",
              trajectory_points, trajectory_colors)

    with (args.output / "pose_alignment_errors.csv").open("w", newline="\n") as stream:
        stream.write("frame_id,center_error,rotation_error_deg\n")
        for path, center_error, rotation_error in zip(recon_paths, residuals, rotation_errors):
            frame_id = int(path.stem.split("_")[-1])
            stream.write(f"{frame_id},{center_error:.17g},{rotation_error:.17g}\n")

    landmarks = args.reconstruction / "landmarks.txt"
    if landmarks.exists():
        output_landmarks = args.output / "landmarks_aligned_to_prior.txt"
        with landmarks.open() as source, output_landmarks.open("w", newline="\n") as target:
            for line in source:
                if not line.strip() or line.startswith("#"):
                    target.write(line)
                    continue
                fields = line.split()
                if len(fields) >= 8:
                    point = scale * (rotation @ np.asarray([float(fields[1]), float(fields[2]), float(fields[3])])) + translation
                    fields[1:4] = [f"{value:.17g}" for value in point]
                target.write(" ".join(fields) + "\n")

    with (args.output / "pose_alignment_summary.txt").open("w", newline="\n") as stream:
        stream.write(f"poses {len(recon_poses)}\npoints {len(points)}\n")
        stream.write(f"scale {scale:.17g}\n")
        stream.write("rotation\n" + "\n".join(" ".join(f"{v:.17g}" for v in row) for row in rotation) + "\n")
        stream.write("translation " + " ".join(f"{v:.17g}" for v in translation) + "\n")
        stream.write(f"camera_center_rmse {np.sqrt(np.mean(residuals ** 2)):.17g}\n")
        stream.write(f"camera_center_median_error {np.median(residuals):.17g}\n")
        stream.write(f"camera_center_max_error {residuals.max():.17g}\n")
        stream.write(f"camera_center_p95_error {np.percentile(residuals, 95):.17g}\n")
        stream.write(f"rotation_median_error_deg {np.median(rotation_errors):.17g}\n")
        stream.write(f"rotation_p95_error_deg {np.percentile(rotation_errors, 95):.17g}\n")
        stream.write(f"rotation_max_error_deg {rotation_errors.max():.17g}\n")

    print(f"poses={len(recon_poses)} points={len(points)} scale={scale:.9g} "
          f"center_rmse={np.sqrt(np.mean(residuals ** 2)):.6g} "
          f"center_max={residuals.max():.6g}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
