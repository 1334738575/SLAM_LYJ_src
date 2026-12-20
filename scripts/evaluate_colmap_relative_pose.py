"""Estimate COLMAP frame-pair relative poses from shared 3D tracks.

The estimated pose is compared with the relative pose computed from the
dataset's prior ``Tcws/tcw_*.txt`` files.  COLMAP fisheye observations are
undistorted before the essential-matrix estimation.
"""

from __future__ import annotations

import argparse
import csv
import json
import re
import struct
from pathlib import Path

import cv2
import numpy as np


CAMERA_MODELS = {
    0: ("SIMPLE_PINHOLE", 3), 1: ("PINHOLE", 4),
    2: ("SIMPLE_RADIAL", 4), 3: ("RADIAL", 5), 4: ("OPENCV", 8),
    5: ("OPENCV_FISHEYE", 8), 6: ("FULL_OPENCV", 12), 7: ("FOV", 5),
    8: ("SIMPLE_RADIAL_FISHEYE", 4), 9: ("RADIAL_FISHEYE", 5),
    10: ("THIN_PRISM_FISHEYE", 12), 11: ("RAD_TAN_THIN_PRISM_FISHEYE", 14),
}
FRAME_RE = re.compile(r"(?:^|/)frame_(\d+)\.jpg$", re.IGNORECASE)


def read_exact(handle, size: int) -> bytes:
    data = handle.read(size)
    if len(data) != size:
        raise ValueError("truncated COLMAP binary file")
    return data


def read_cameras(path: Path):
    cameras = {}
    with path.open("rb") as handle:
        count = struct.unpack("<Q", read_exact(handle, 8))[0]
        for _ in range(count):
            camera_id, model_id = struct.unpack("<ii", read_exact(handle, 8))
            width, height = struct.unpack("<QQ", read_exact(handle, 16))
            model, parameter_count = CAMERA_MODELS[model_id]
            params = struct.unpack(
                f"<{parameter_count}d", read_exact(handle, 8 * parameter_count)
            )
            cameras[camera_id] = {
                "model": model, "width": width, "height": height,
                "params": np.asarray(params, dtype=np.float64),
            }
    return cameras


def read_images_and_tracks(path: Path):
    images = {}
    tracks = {}
    with path.open("rb") as handle:
        count = struct.unpack("<Q", read_exact(handle, 8))[0]
        for _ in range(count):
            image_id = struct.unpack("<I", read_exact(handle, 4))[0]
            qvec = struct.unpack("<4d", read_exact(handle, 32))
            tvec = struct.unpack("<3d", read_exact(handle, 24))
            camera_id = struct.unpack("<i", read_exact(handle, 4))[0]
            name_bytes = bytearray()
            while True:
                byte = read_exact(handle, 1)
                if byte == b"\0":
                    break
                name_bytes.extend(byte)
            name = name_bytes.decode("utf-8")
            point_count = struct.unpack("<Q", read_exact(handle, 8))[0]
            observations = []
            for _ in range(point_count):
                x, y, point3d_id = struct.unpack("<ddq", read_exact(handle, 24))
                if point3d_id >= 0:
                    observations.append((int(point3d_id), np.array([x, y], dtype=np.float64)))
            images[image_id] = {
                "name": name, "camera_id": camera_id,
                "qvec": qvec, "tvec": np.asarray(tvec, dtype=np.float64),
                "observations": observations,
            }
            for point_id, uv in observations:
                tracks.setdefault(point_id, {})[image_id] = uv
    return images, tracks


def qvec_to_rotation(qvec):
    qw, qx, qy, qz = qvec
    return np.array([
        [1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)],
        [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)],
        [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)],
    ], dtype=np.float64)


def read_prior_pose(path: Path):
    rows = []
    for line in path.read_text(encoding="ascii").splitlines():
        values = [float(value) for value in line.split()]
        if values:
            rows.append(values)
    if len(rows) >= 6 and all(len(row) >= 3 for row in rows[:3]):
        rotation = np.asarray(rows[:3], dtype=np.float64)[:, :3]
        translation = np.asarray([rows[3][0], rows[4][0], rows[5][0]], dtype=np.float64)
    elif len(rows) >= 3 and all(len(row) >= 4 for row in rows[:3]):
        matrix = np.asarray(rows[:3], dtype=np.float64)
        rotation, translation = matrix[:, :3], matrix[:, 3]
    else:
        raise ValueError(f"unsupported pose format: {path}")
    return rotation, translation


def relative_pose(rotation_a, translation_a, rotation_b, translation_b):
    rotation = rotation_b @ rotation_a.T
    translation = translation_b - rotation @ translation_a
    return rotation, translation


def compose_pose(rotation_a, translation_a, rotation_b, translation_b):
    """Return the matrix product (Ra,ta) * (Rb,tb)."""
    return rotation_a @ rotation_b, rotation_a @ translation_b + translation_a


def rotation_error_deg(estimated, truth):
    delta = estimated @ truth.T
    cosine = np.clip((np.trace(delta) - 1.0) * 0.5, -1.0, 1.0)
    return float(np.degrees(np.arccos(cosine)))


def direction_error_deg(estimated, truth):
    if np.linalg.norm(estimated) < 1e-12 or np.linalg.norm(truth) < 1e-12:
        return float("nan")
    cosine = np.clip(np.dot(estimated, truth) / (np.linalg.norm(estimated) * np.linalg.norm(truth)), -1.0, 1.0)
    return float(np.degrees(np.arccos(cosine)))


def normalized_points(points, camera):
    model = camera["model"]
    params = camera["params"]
    if model == "OPENCV_FISHEYE":
        fx, fy, cx, cy = params[:4]
        matrix = np.array([[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]])
        undistorted = cv2.fisheye.undistortPoints(
            points.reshape(-1, 1, 2), matrix, params[4:8], P=np.eye(3)
        )
        return undistorted.reshape(-1, 2)
    if model == "PINHOLE":
        fx, fy, cx, cy = params[:4]
        return np.column_stack(((points[:, 0] - cx) / fx, (points[:, 1] - cy) / fy))
    raise ValueError(f"unsupported evaluation camera model: {model}")


def estimate_relative_pose(points_a, points_b, camera, threshold_px):
    normalized_a = normalized_points(points_a, camera)
    normalized_b = normalized_points(points_b, camera)
    focal = float(min(camera["params"][0], camera["params"][1]))
    threshold = threshold_px / focal
    essential, mask = cv2.findEssentialMat(
        normalized_a, normalized_b, cameraMatrix=np.eye(3),
        method=cv2.RANSAC, prob=0.999, threshold=threshold,
    )
    if essential is None or mask is None:
        return None
    if essential.shape != (3, 3):
        essential = essential[:3, :3]
    inlier_mask = mask.ravel().astype(bool)
    if int(inlier_mask.sum()) < 8:
        return None
    count, rotation, translation, pose_mask = cv2.recoverPose(
        essential, normalized_a, normalized_b, np.eye(3), mask=mask
    )
    if count < 8:
        return None
    return rotation, translation.ravel(), inlier_mask, int(count), normalized_a, normalized_b


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dataset", type=Path, required=True)
    parser.add_argument("--model", type=Path, help="COLMAP sparse/0; defaults to dataset/sparse/0")
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--camera", default="cam0", help="image name prefix, e.g. cam0 or cam1")
    parser.add_argument("--max-frame", type=int, default=20)
    parser.add_argument("--window", type=int, default=10)
    parser.add_argument("--min-correspondences", type=int, default=30)
    parser.add_argument("--threshold-px", type=float, default=1.5)
    args = parser.parse_args()
    model = args.model or (args.dataset / "sparse" / "0")
    args.output_dir.mkdir(parents=True, exist_ok=True)

    cameras = read_cameras(model / "cameras.bin")
    images, tracks = read_images_and_tracks(model / "images.bin")
    selected = {}
    for image_id, image in images.items():
        match = FRAME_RE.search(image["name"].replace("\\", "/"))
        if match is None or not image["name"].replace("\\", "/").startswith(args.camera + "/"):
            continue
        frame = int(match.group(1)) - 1
        if 0 <= frame < args.max_frame:
            selected[frame] = (image_id, image)
    if len(selected) < 2:
        raise RuntimeError(f"found only {len(selected)} {args.camera} frames")
    camera_ids = {image["camera_id"] for _, image in selected.values()}
    if len(camera_ids) != 1:
        raise RuntimeError(f"multiple camera ids in {args.camera}: {camera_ids}")
    camera = cameras[next(iter(camera_ids))]

    prior_root = args.dataset / "Tcws"
    frame_for_image = {image_id: frame for frame, (image_id, _) in selected.items()}
    pair_points = {}
    # Invert the COLMAP point tracks once.  Scanning every track for every
    # candidate pair is quadratic in the number of frames and becomes costly
    # for the 200-frame dataset.
    for observations in tracks.values():
        selected_observations = [
            (frame_for_image[image_id], uv)
            for image_id, uv in observations.items()
            if image_id in frame_for_image
        ]
        selected_observations.sort(key=lambda item: item[0])
        for index, (frame_a, uv_a) in enumerate(selected_observations):
            for frame_b, uv_b in selected_observations[index + 1:]:
                if frame_b - frame_a > args.window:
                    break
                key = (frame_a, frame_b)
                if key not in pair_points:
                    pair_points[key] = ([], [])
                pair_points[key][0].append(uv_a)
                pair_points[key][1].append(uv_b)

    if args.camera == "cam1":
        tlr_values = np.fromstring((args.dataset / "Tlr.txt").read_text(encoding="ascii"), sep=" ")
        if tlr_values.size < 12:
            raise RuntimeError("Tlr.txt must contain at least 12 values")
        tlr_r = tlr_values[:9].reshape(3, 3)
        tlr_t = tlr_values[9:12]
    else:
        tlr_r, tlr_t = np.eye(3), np.zeros(3)
    rows = []
    attempted = 0
    failed = 0
    for frame_a in sorted(selected):
        for frame_b in sorted(selected):
            if frame_b <= frame_a or frame_b - frame_a > args.window:
                continue
            image_a_id, image_a = selected[frame_a]
            image_b_id, image_b = selected[frame_b]
            common = pair_points.get((frame_a, frame_b), ([], []))
            attempted += 1
            if len(common[0]) < args.min_correspondences:
                failed += 1
                continue
            points_a = np.asarray(common[0], dtype=np.float64)
            points_b = np.asarray(common[1], dtype=np.float64)
            estimate = estimate_relative_pose(points_a, points_b, camera, args.threshold_px)
            if estimate is None:
                failed += 1
                continue
            estimated_r, estimated_t, mask, inliers, norm_a, norm_b = estimate
            prior_r_a, prior_t_a = read_prior_pose(prior_root / f"tcw_{frame_a}.txt")
            prior_r_b, prior_t_b = read_prior_pose(prior_root / f"tcw_{frame_b}.txt")
            # Tlr maps right-camera coordinates to left-camera coordinates;
            # therefore Tcw_right = inverse(Tlr) * Tcw_left.
            if args.camera == "cam1":
                inv_r = tlr_r.T
                inv_t = -inv_r @ tlr_t
                prior_r_a, prior_t_a = compose_pose(inv_r, inv_t, prior_r_a, prior_t_a)
                prior_r_b, prior_t_b = compose_pose(inv_r, inv_t, prior_r_b, prior_t_b)
            truth_r, truth_t = relative_pose(prior_r_a, prior_t_a, prior_r_b, prior_t_b)
            rows.append({
                "frame_a": frame_a, "frame_b": frame_b,
                "image_a_id": image_a_id, "image_b_id": image_b_id,
                "correspondences": len(common[0]), "ransac_inliers": int(mask.sum()),
                "cheirality_inliers": inliers,
                "rotation_error_deg": rotation_error_deg(estimated_r, truth_r),
                "translation_direction_error_deg": direction_error_deg(estimated_t, truth_t),
                "prior_translation_norm": float(np.linalg.norm(truth_t)),
                "estimated_translation": estimated_t.tolist(),
                "prior_relative_translation": truth_t.tolist(),
            })

    if rows:
        rot = np.asarray([row["rotation_error_deg"] for row in rows])
        trans = np.asarray([row["translation_direction_error_deg"] for row in rows])
        summary = {
            "camera": args.camera, "max_frame": args.max_frame, "window": args.window,
            "camera_model": camera["model"], "camera_id": next(iter(camera_ids)),
            "attempted_pairs": attempted, "successful_pairs": len(rows), "failed_pairs": failed,
            "rotation_error_deg": {
                "median": float(np.percentile(rot, 50)), "p95": float(np.percentile(rot, 95)),
                "mean": float(rot.mean()), "max": float(rot.max()),
            },
            "translation_direction_error_deg": {
                "median": float(np.percentile(trans, 50)), "p95": float(np.percentile(trans, 95)),
                "mean": float(trans.mean()), "max": float(trans.max()),
            },
            "median_correspondences": float(np.median([row["correspondences"] for row in rows])),
            "median_ransac_inliers": float(np.median([row["ransac_inliers"] for row in rows])),
        }
    else:
        summary = {"camera": args.camera, "attempted_pairs": attempted, "successful_pairs": 0, "failed_pairs": failed}
    (args.output_dir / "summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    with (args.output_dir / "pair_results.csv").open("w", newline="", encoding="utf-8") as handle:
        fields = list(rows[0].keys()) if rows else ["frame_a", "frame_b"]
        writer = csv.DictWriter(handle, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
