#!/usr/bin/env python3
"""Re-triangulate COLMAP multi-view tracks with the dataset prior poses.

COLMAP's point cloud contains one point per consistent multi-view track.  This
tool keeps that track structure, chooses a wide-baseline observation pair, and
re-triangulates the point with ``Tcws/tcw_*.txt`` before checking every
observation in the track.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np

SCRIPT_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(SCRIPT_DIR))
import run_colmap_current_pipeline as colmap  # noqa: E402
import triangulate_groundtruth as triang  # noqa: E402


def write_ply(path: Path, points: np.ndarray, colors: np.ndarray) -> None:
    with path.open("w", encoding="ascii", newline="\n") as stream:
        stream.write("ply\nformat ascii 1.0\n")
        stream.write(f"element vertex {len(points)}\n")
        stream.write("property float x\nproperty float y\nproperty float z\n")
        stream.write("property uchar red\nproperty uchar green\nproperty uchar blue\n")
        stream.write("element face 0\nproperty list uchar int vertex_indices\nend_header\n")
        for point, color in zip(points, colors):
            stream.write("%.9g %.9g %.9g %d %d %d\n" % (*point, *color))


def read_prior_pose(dataset: Path, source_frame: int) -> np.ndarray:
    return triang.read_pose(dataset / "Tcws" / f"tcw_{source_frame}.txt")


def all_projection_errors(point: np.ndarray, observations: list[tuple[int, np.ndarray]],
                          poses: list[np.ndarray], params: np.ndarray) -> tuple[float, float, bool]:
    errors = []
    positive = True
    for frame_id, uv in observations:
        camera_point = poses[frame_id][:3, :3] @ point + poses[frame_id][:3, 3]
        ray = triang.fisheye_ray(float(uv[0]), float(uv[1]), params)
        positive = positive and float(np.dot(camera_point, ray)) > 0.0
        projected = triang.project_fisheye(camera_point, params)
        if not np.all(np.isfinite(projected)):
            return math.inf, 0.0, False
        errors.append(float(np.linalg.norm(projected - uv)))
    if not errors:
        return math.inf, 0.0, False
    max_error = max(errors)
    # The largest viewing angle at the reconstructed point is the useful
    # baseline test; it rejects unstable low-parallax tracks.
    rays = []
    for frame_id, _ in observations:
        center = -poses[frame_id][:3, :3].T @ poses[frame_id][:3, 3]
        vector = point - center
        norm = np.linalg.norm(vector)
        if norm > 1e-12:
            rays.append(vector / norm)
    directions = np.asarray(rays)
    max_angle = math.degrees(math.acos(float(np.clip(
        np.min(directions @ directions.T), -1.0, 1.0)))) if len(rays) > 1 else 0.0
    return max_error, max_angle, positive


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dataset", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--camera-prefix", default="cam0")
    parser.add_argument("--max-frames", type=int, default=200)
    parser.add_argument("--max-error", type=float, default=2.0)
    parser.add_argument("--min-parallax-deg", type=float, default=1.5)
    parser.add_argument("--min-track-length", type=int, default=2)
    parser.add_argument("--ba-input-dir", type=Path,
                        help="export prior poses, keypoints and accepted tracks for --landmark-only")
    args = parser.parse_args()

    sparse = args.dataset / "sparse" / "0"
    cameras = colmap.read_cameras(sparse / "cameras.bin")
    images, tracks = colmap.read_images(sparse / "images.bin", args.camera_prefix, args.max_frames)
    selected = colmap.selected_images(images, args.camera_prefix, args.max_frames)
    id_to_frame = {image["image_id"]: index for index, image in enumerate(selected)}
    camera_ids = {image["camera_id"] for image in selected}
    if len(camera_ids) != 1:
        raise RuntimeError(f"selected images use multiple cameras: {sorted(camera_ids)}")
    camera = cameras[next(iter(camera_ids))]
    model, params = colmap.project_camera(camera, "fisheye")
    if model != "fisheye":
        raise RuntimeError("this tool currently requires a fisheye COLMAP camera")
    poses = [read_prior_pose(args.dataset, image["source_frame"] - 1) for image in selected]
    reference = colmap.read_points(sparse / "points3D.bin")
    reference_selected = sum(
        1 for point_id in reference
        if any(image_id in id_to_frame for image_id in tracks.get(point_id, {}))
    )

    accepted = []
    accepted_reference = []
    accepted_tracks = []
    colors = []
    errors = []
    parallaxes = []
    rejected_short = rejected_geometry = 0
    for point_id, (reference_xyz, rgb) in reference.items():
        observations = [(id_to_frame[image_id], value[1])
                        for image_id, value in tracks.get(point_id, {}).items()
                        if image_id in id_to_frame]
        if len(observations) < args.min_track_length:
            rejected_short += 1
            continue
        # Select the widest camera-center baseline in this track.
        centers = np.asarray([-poses[fid][:3, :3].T @ poses[fid][:3, 3]
                              for fid, _ in observations])
        baseline2 = np.sum((centers[:, None, :] - centers[None, :, :]) ** 2, axis=2)
        best = np.unravel_index(np.argmax(baseline2), baseline2.shape)
        left, right = observations[best[0]], observations[best[1]]
        result = triang.triangulate_pair(left[1], right[1], poses[left[0]], poses[right[0]], model, params)
        if result is None:
            rejected_geometry += 1
            continue
        point, _ = result
        max_error, parallax, positive = all_projection_errors(point, observations, poses, params)
        if (not positive or max_error > args.max_error or
                parallax < args.min_parallax_deg):
            rejected_geometry += 1
            continue
        accepted.append(point)
        accepted_reference.append(reference_xyz)
        accepted_tracks.append((point_id, [(id_to_frame[i], value[0])
                               for i, value in tracks[point_id].items() if i in id_to_frame]))
        colors.append(rgb)
        errors.append(max_error)
        parallaxes.append(parallax)

    points = np.asarray(accepted, dtype=np.float64).reshape((-1, 3))
    point_colors = np.asarray(colors, dtype=np.uint8).reshape((-1, 3))
    args.output.parent.mkdir(parents=True, exist_ok=True)
    write_ply(args.output, points, point_colors)
    if args.ba_input_dir:
        run = args.ba_input_dir
        run.mkdir(parents=True, exist_ok=True)
        with (run / "epipolar.txt").open("w", encoding="ascii") as f:
            f.write(f"FrameSize {len(selected)}\ncamera fisheye 8 " +
                    " ".join(format(x, '.17g') for x in params) + "\n")
            for fid, image in enumerate(selected):
                f.write(f"fid {fid}\nimageSize {camera['width']} {camera['height']}\n"
                        f"kpSize {len(image['observations'])}\n")
                f.write(" ".join(f"{o[1][0]:.17g} {o[1][1]:.17g}" for o in image['observations']) + "\n")
            f.write("MatchPairSize 0\n")
        with (run / "globalPoses2.txt").open("w", encoding="ascii") as f:
            f.write(f"FrameSize {len(poses)}\n")
            for fid, pose in enumerate(poses):
                f.write(f"id {fid}\nR\n")
                np.savetxt(f, pose[:3, :3], fmt="%.17g")
                f.write("t\n")
                np.savetxt(f, pose[:3, 3], fmt="%.17g")
        with (run / "triangle_landmarks_shared.txt").open("w", encoding="ascii") as f:
            f.write(f"LandmarkSize {len(points)}\n")
            for point, (pid, observations) in zip(points, accepted_tracks):
                f.write(f"id {pid} xyz " + " ".join(format(x, '.17g') for x in point) +
                        f" obs {len(observations)}\n")
                for fid, kp in observations:
                    f.write(f"{fid} {kp}\n")
        np.savez_compressed(run / "reference.npz", ids=[p[0] for p in accepted_tracks],
                            xyz=accepted_reference, colors=point_colors, params=params)
    if accepted:
        distances = np.linalg.norm(points - np.asarray(accepted_reference), axis=1)
        distance_summary = {
        "accepted_vs_colmap_median": float(np.median(distances)),
        "accepted_vs_colmap_p95": float(np.percentile(distances, 95)),
        } if len(distances) else {}
    else:
        distance_summary = {}
    summary = {
        "selected_images": len(selected),
        "reference_colmap_points": len(reference),
        "reference_colmap_points_in_selected_frames": reference_selected,
        "accepted_points": int(len(points)),
        "rejected_short_tracks": rejected_short,
        "rejected_geometry": rejected_geometry,
        "max_reprojection_error_px": args.max_error,
        "min_parallax_deg": args.min_parallax_deg,
        "reprojection_error_median_px": float(np.median(errors)) if errors else None,
        "reprojection_error_p95_px": float(np.percentile(errors, 95)) if errors else None,
        "parallax_median_deg": float(np.median(parallaxes)) if parallaxes else None,
        **distance_summary,
    }
    summary_path = args.output.with_suffix(".json")
    summary_path.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(summary, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
