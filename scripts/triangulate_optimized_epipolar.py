#!/usr/bin/env python3
"""Triangulate the current filtered COLMAP matches with optimized poses."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np

SCRIPT_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(SCRIPT_DIR))
import run_colmap_current_pipeline as colmap  # noqa: E402
import triangulate_groundtruth as triang  # noqa: E402
from triangulate_colmap_tracks_with_prior import write_ply  # noqa: E402


def read_epipolar(path: Path):
    lines = path.read_text(encoding="ascii").splitlines()
    if not lines or not lines[0].startswith("FrameSize "):
        raise ValueError(f"invalid epipolar file: {path}")
    frame_count = int(lines[0].split()[1])
    camera_tokens = lines[1].split()
    if camera_tokens[:2] != ["camera", "fisheye"]:
        raise ValueError("expected a global fisheye camera record")
    parameter_count = int(camera_tokens[2])
    params = np.asarray([float(value) for value in camera_tokens[3:]], dtype=np.float64)
    if params.size != parameter_count:
        raise ValueError("invalid fisheye parameter count")
    keypoints = [None] * frame_count
    index = 2
    for _ in range(frame_count):
        if not lines[index].startswith("fid "):
            raise ValueError(f"invalid frame record near line {index + 1}")
        fid = int(lines[index].split()[1])
        index += 1
        if lines[index].startswith("camera "):
            index += 1
        image_size = lines[index].split()
        if image_size[0] != "imageSize":
            raise ValueError("missing imageSize")
        index += 1
        kp_count = int(lines[index].split()[1])
        index += 1
        values = []
        while len(values) < 2 * kp_count:
            values.extend(float(value) for value in lines[index].split())
            index += 1
        keypoints[fid] = np.asarray(values, dtype=np.float64).reshape(kp_count, 2)
    if lines[index].split()[0] != "MatchPairSize":
        raise ValueError("missing MatchPairSize")
    pair_count = int(lines[index].split()[1])
    index += 1
    matches = []
    for _ in range(pair_count):
        first = lines[index].split()
        id1, id2 = int(first[1]), int(first[3])
        index += 1
        if lines[index].startswith("model "):
            index += 1
        match_count = int(lines[index].split()[1])
        index += 1
        values = []
        while len(values) < 2 * match_count:
            values.extend(int(value) for value in lines[index].split())
            index += 1
        pairs = np.asarray(values, dtype=np.int64).reshape(match_count, 2)
        matches.append((id1, id2, pairs))
    return params, [points for points in keypoints], matches


def stats(values):
    values = np.asarray(values, dtype=np.float64)
    return {
        "count": int(values.size),
        "median": float(np.median(values)) if values.size else None,
        "p95": float(np.percentile(values, 95)) if values.size else None,
        "rmse": float(np.sqrt(np.mean(values ** 2))) if values.size else None,
        "max": float(np.max(values)) if values.size else None,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dataset", type=Path, required=True)
    parser.add_argument("--run", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--max-error", type=float, default=4.0)
    parser.add_argument("--voxel-size", type=float, default=0.01)
    parser.add_argument("--max-matches", type=int, default=500000,
                        help="maximum filtered matches to triangulate; 0 means all")
    args = parser.parse_args()

    params, keypoints, matches = read_epipolar(args.run / "epipolar.txt")
    poses = colmap.read_project_poses(args.run / "globalPoses_epipolar_optimized.txt")
    if len(poses) != len(keypoints):
        raise ValueError("pose/keypoint frame count mismatch")

    points = []
    errors = []
    rejected = 0
    processed = 0
    for frame_a, frame_b, pair_matches in matches:
        for query, train in pair_matches:
            if args.max_matches > 0 and processed >= args.max_matches:
                break
            processed += 1
            result = triang.triangulate_pair(
                keypoints[frame_a][query], keypoints[frame_b][train],
                np.block([[poses[frame_a][0], poses[frame_a][1][:, None]],
                          [np.zeros((1, 3)), np.ones((1, 1))]]),
                np.block([[poses[frame_b][0], poses[frame_b][1][:, None]],
                          [np.zeros((1, 3)), np.ones((1, 1))]]),
                "fisheye", params)
            if result is None or result[1] > args.max_error:
                rejected += 1
                continue
            point = result[0]
            pose_a = poses[frame_a]
            pose_b = poses[frame_b]
            ray_a = triang.fisheye_ray(float(keypoints[frame_a][query][0]),
                                       float(keypoints[frame_a][query][1]), params)
            ray_b = triang.fisheye_ray(float(keypoints[frame_b][train][0]),
                                       float(keypoints[frame_b][train][1]), params)
            direction_a = pose_a[0].T @ ray_a
            direction_b = pose_b[0].T @ ray_b
            center_a = -pose_a[0].T @ pose_a[1]
            center_b = -pose_b[0].T @ pose_b[1]
            depth_a = float(direction_a.dot(point - center_a))
            depth_b = float(direction_b.dot(point - center_b))
            parallax = np.degrees(np.arccos(np.clip(
                direction_a.dot(direction_b) /
                max(np.linalg.norm(direction_a) * np.linalg.norm(direction_b), 1e-15), -1.0, 1.0)))
            if depth_a <= 0.0 or depth_b <= 0.0 or parallax < 1.5:
                rejected += 1
                continue
            points.append(point)
            errors.append(result[1])
        if args.max_matches > 0 and processed >= args.max_matches:
            break
    points = np.asarray(points, dtype=np.float64).reshape((-1, 3))
    colors = np.tile(np.asarray([[80, 220, 255]], dtype=np.uint8), (len(points), 1))
    write_ply(args.output, points, colors)

    dedup = points
    if args.voxel_size > 0 and len(points):
        keys = np.floor(points / args.voxel_size).astype(np.int64)
        _, indices = np.unique(keys, axis=0, return_index=True)
        dedup = points[np.sort(indices)]
        write_ply(args.output.with_name(args.output.stem + "_dedup.ply"), dedup,
                  np.tile(np.asarray([[80, 220, 255]], dtype=np.uint8), (len(dedup), 1)))

    sparse = args.dataset / "sparse" / "0"
    reference = colmap.read_points(sparse / "points3D.bin")
    reference_xyz = np.asarray([value[0] for value in reference.values()], dtype=np.float64)
    distance = []
    if len(dedup) and len(reference_xyz):
        try:
            from scipy.spatial import cKDTree
            distance = cKDTree(reference_xyz).query(dedup, workers=-1)[0]
        except ImportError:
            pass
    summary = {
        "frames": len(keypoints),
        "filtered_pairs": len(matches),
        "input_matches": int(sum(len(pair[2]) for pair in matches)),
        "processed_matches": int(processed),
        "accepted_points": int(len(points)),
        "rejected_matches": int(rejected),
        "points_after_voxel_dedup": int(len(dedup)),
        "max_reprojection_error_px": args.max_error,
        "voxel_size": args.voxel_size,
        "reprojection_error_px": stats(errors),
        "nearest_colmap_distance": stats(distance),
    }
    args.output.with_suffix(".json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(summary, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
