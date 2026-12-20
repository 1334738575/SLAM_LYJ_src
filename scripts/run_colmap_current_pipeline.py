#!/usr/bin/env python3
"""Run the current matching/pose/triangulation pipeline on a COLMAP model.

The COLMAP sparse model supplies the 2D observations, image poses, and the
shared POINT3D tracks.  Those tracks are converted to the project's text
feature/match format, then the existing C++ executable performs its normal
filtering, relative-pose optimization, and landmark optimization stages.
"""

from __future__ import annotations

import argparse
import json
import re
import shutil
import sqlite3
import struct
import subprocess
from collections import defaultdict
from pathlib import Path

import numpy as np


CAMERA_MODELS = {
    0: ("SIMPLE_PINHOLE", 3),
    1: ("PINHOLE", 4),
    2: ("SIMPLE_RADIAL", 4),
    3: ("RADIAL", 5),
    4: ("OPENCV", 8),
    5: ("OPENCV_FISHEYE", 8),
    6: ("FULL_OPENCV", 12),
    7: ("FOV", 5),
    8: ("SIMPLE_RADIAL_FISHEYE", 4),
    9: ("RADIAL_FISHEYE", 5),
    10: ("THIN_PRISM_FISHEYE", 12),
    11: ("RAD_TAN_THIN_PRISM_FISHEYE", 14),
}
FRAME_RE = re.compile(r"(?:^|/)frame_(\d+)\.[^.]+$", re.IGNORECASE)


def read_exact(stream, size: int) -> bytes:
    value = stream.read(size)
    if len(value) != size:
        raise ValueError("truncated COLMAP binary file")
    return value


def read_cameras(path: Path) -> dict[int, dict]:
    result = {}
    with path.open("rb") as stream:
        count = struct.unpack("<Q", read_exact(stream, 8))[0]
        for _ in range(count):
            camera_id, model_id = struct.unpack("<ii", read_exact(stream, 8))
            width, height = struct.unpack("<QQ", read_exact(stream, 16))
            if model_id not in CAMERA_MODELS:
                raise ValueError(f"unsupported COLMAP camera model id {model_id}")
            model, parameter_count = CAMERA_MODELS[model_id]
            params = struct.unpack(f"<{parameter_count}d", read_exact(stream, 8 * parameter_count))
            result[camera_id] = {
                "model": model,
                "width": int(width),
                "height": int(height),
                "params": tuple(float(value) for value in params),
            }
    return result


def read_images(path: Path, prefix: str = "", max_frames: int = 0) -> tuple[list[dict], dict[int, dict[int, tuple[int, np.ndarray, int]]]]:
    images = []
    tracks: dict[int, dict[int, tuple[int, np.ndarray, int]]] = defaultdict(dict)
    with path.open("rb") as stream:
        count = struct.unpack("<Q", read_exact(stream, 8))[0]
        for _ in range(count):
            image_id = struct.unpack("<I", read_exact(stream, 4))[0]
            qvec = struct.unpack("<4d", read_exact(stream, 32))
            tvec = struct.unpack("<3d", read_exact(stream, 24))
            camera_id = struct.unpack("<i", read_exact(stream, 4))[0]
            name_bytes = bytearray()
            while True:
                byte = read_exact(stream, 1)
                if byte == b"\0":
                    break
                name_bytes.extend(byte)
            name = name_bytes.decode("utf-8")
            normalized_name = name.replace("\\", "/")
            name_match = FRAME_RE.search(normalized_name)
            if name_match is not None:
                source_frame = int(name_match.group(1))
            else:
                try:
                    source_frame = int(Path(normalized_name).stem)
                except ValueError:
                    source_frame = -1
            selected_candidate = (
                (not prefix or normalized_name.startswith(prefix.rstrip("/") + "/"))
                and (max_frames <= 0 or 0 <= source_frame <= max_frames)
            )
            point_count = struct.unpack("<Q", read_exact(stream, 8))[0]
            observations = []
            for point2d_index in range(point_count):
                x, y, point3d_id = struct.unpack("<ddq", read_exact(stream, 24))
                if not selected_candidate:
                    continue
                observation = (int(point2d_index), np.array([x, y], dtype=np.float64), int(point3d_id))
                observations.append(observation)
                if point3d_id >= 0:
                    tracks[int(point3d_id)][image_id] = observation
            if selected_candidate:
                images.append({
                "image_id": image_id,
                "name": name,
                "camera_id": camera_id,
                "qvec": qvec,
                "tvec": tvec,
                "observations": observations,
                })
    return images, tracks


def read_points(path: Path) -> dict[int, tuple[np.ndarray, tuple[int, int, int]]]:
    points = {}
    with path.open("rb") as stream:
        count = struct.unpack("<Q", read_exact(stream, 8))[0]
        for _ in range(count):
            point_id = struct.unpack("<Q", read_exact(stream, 8))[0]
            xyz = np.asarray(struct.unpack("<3d", read_exact(stream, 24)), dtype=np.float64)
            rgb = struct.unpack("<3B", read_exact(stream, 3))
            read_exact(stream, 8)  # reprojection error
            track_length = struct.unpack("<Q", read_exact(stream, 8))[0]
            read_exact(stream, 8 * track_length)
            points[int(point_id)] = (xyz, rgb)
    return points


def read_database_matches(path: Path, selected_ids: set[int], verified: bool = True) -> tuple[dict[int, np.ndarray], list[tuple[int, int, list[tuple[int, int]]]]]:
    """Read COLMAP keypoints and pair matches for selected images.

    COLMAP stores descriptor matches in ``matches`` and the geometrically
    verified subset in ``two_view_geometries``.  The latter is the correct
    input when evaluating the reconstruction pipeline against COLMAP's
    verified correspondences.
    """
    keypoints: dict[int, np.ndarray] = {}
    pairs: list[tuple[int, int, list[tuple[int, int]]]] = []
    connection = sqlite3.connect(str(path))
    try:
        for image_id in selected_ids:
            row = connection.execute(
                "SELECT rows, cols, data FROM keypoints WHERE image_id = ?", (image_id,)
            ).fetchone()
            if row is None:
                continue
            rows, cols, blob = row
            values = np.frombuffer(blob, dtype=np.float32)
            if int(rows) * int(cols) != values.size or int(cols) < 2:
                raise ValueError(f"invalid keypoints blob for image {image_id}")
            keypoints[image_id] = values.reshape(int(rows), int(cols))[:, :2].astype(np.float64)

        pair_limit = 2147483647
        ordered_ids = sorted(selected_ids)
        candidate_pairs = [
            ordered_ids[left] * pair_limit + ordered_ids[right]
            for left in range(len(ordered_ids))
            for right in range(left + 1, len(ordered_ids))
        ]
        # SQLite's default bound-parameter limit is commonly 999. Query only
        # selected frame pairs instead of scanning a multi-gigabyte database.
        for start in range(0, len(candidate_pairs), 900):
            chunk = candidate_pairs[start:start + 900]
            placeholders = ",".join("?" for _ in chunk)
            table = "two_view_geometries" if verified else "matches"
            query = f"SELECT pair_id, rows, cols, data FROM {table} WHERE pair_id IN ({placeholders})"
            for pair_id, rows, cols, blob in connection.execute(query, chunk):
                if blob is None or rows is None or cols is None:
                    continue
                image_a = int(pair_id) // pair_limit
                image_b = int(pair_id) % pair_limit
                values = np.frombuffer(blob, dtype=np.uint32)
                if int(rows) * int(cols) != values.size or int(cols) < 2:
                    continue
                matches = [(int(row[0]), int(row[1])) for row in values.reshape(int(rows), int(cols))]
                pairs.append((image_a, image_b, matches))
    finally:
        connection.close()
    return keypoints, pairs


def qvec_to_rotation(qvec: tuple[float, ...]) -> np.ndarray:
    qw, qx, qy, qz = qvec
    return np.array([
        [1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)],
        [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)],
        [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)],
    ], dtype=np.float64)


def selected_images(images: list[dict], prefix: str, max_frames: int) -> list[dict]:
    selected = []
    for image in images:
        name = image["name"].replace("\\", "/")
        if prefix and not name.startswith(prefix.rstrip("/") + "/"):
            continue
        match = FRAME_RE.search(name)
        if match is None:
            stem = Path(name).stem
            if not stem.isdigit():
                continue
            frame_number = int(stem)
        else:
            frame_number = int(match.group(1))
        image = dict(image)
        image["source_frame"] = frame_number
        selected.append(image)
    selected.sort(key=lambda item: (item["source_frame"], item["name"]))
    return selected[:max_frames]


def project_camera(camera: dict, override: str) -> tuple[str, tuple[float, ...]]:
    model = camera["model"]
    params = camera["params"]
    if override == "fisheye" or (override == "auto" and model == "OPENCV_FISHEYE"):
        if model != "OPENCV_FISHEYE" or len(params) != 8:
            raise ValueError(f"--camera-model fisheye requires OPENCV_FISHEYE, got {model}")
        return "fisheye", params
    if override == "pinhole" and model == "PINHOLE":
        return "pinhole", params
    if model == "PINHOLE":
        return "pinhole", params
    if model == "SIMPLE_PINHOLE":
        return "pinhole", (params[0], params[0], params[1], params[2])
    raise ValueError(
        f"COLMAP model {model} cannot be represented by the current pipeline; "
        "use PINHOLE/SIMPLE_PINHOLE or OPENCV_FISHEYE"
    )


def write_pose(path: Path, image: dict) -> None:
    rotation = qvec_to_rotation(image["qvec"])
    tvec = image["tvec"]
    lines = [
        " ".join(f"{value:.17g}" for value in (*rotation[row], tvec[row]))
        for row in range(3)
    ]
    path.write_text("\n".join(lines) + "\n", encoding="ascii", newline="\n")


def copy_prior_pose(path: Path, prior_root: Path, prior_index: int) -> None:
    """Copy a dataset Tcws pose into the prepared rt_<index>.txt slot."""
    source = prior_root / "Tcws" / f"tcw_{prior_index}.txt"
    if not source.is_file():
        raise FileNotFoundError(f"prior pose not found: {source}")
    shutil.copyfile(source, path)


def read_tcw_pose(path: Path) -> tuple[np.ndarray, np.ndarray]:
    """Read the dataset's six-line Tcws/tcw_*.txt pose format."""
    rows = [
        [float(value) for value in line.split()]
        for line in path.read_text(encoding="ascii").splitlines()
        if line.split()
    ]
    if len(rows) >= 6 and all(len(row) == 3 for row in rows[:3]) and all(len(row) == 1 for row in rows[3:6]):
        return np.asarray(rows[:3], dtype=np.float64), np.asarray(
            [row[0] for row in rows[3:6]], dtype=np.float64)
    if len(rows) >= 3 and all(len(row) >= 4 for row in rows[:3]):
        matrix = np.asarray(rows[:3], dtype=np.float64)
        return matrix[:, :3], matrix[:, 3]
    raise ValueError(f"unsupported prior pose format: {path}")


def write_prior_global_pose(path: Path, selected: list[dict], prior_root: Path) -> None:
    """Write prior Tcws poses in the globalPose/globalPoses format."""
    lines = [f"FrameSize {len(selected)}"]
    for index, image in enumerate(selected):
        source_frame = int(image["source_frame"]) - 1
        rotation, translation = read_tcw_pose(
            prior_root / "Tcws" / f"tcw_{source_frame}.txt")
        lines.extend([f"id {index}", "R"])
        lines.append(
            "[" + ", ".join(f"{value:.17g}" for value in rotation[0]) + ";"
            + "\n " + ", ".join(f"{value:.17g}" for value in rotation[1]) + ";"
            + "\n " + ", ".join(f"{value:.17g}" for value in rotation[2]) + "]"
        )
        lines.extend(["t", "[" + ", ".join(f"{value:.17g}" for value in translation) + "]"])
    path.write_text("\n".join(lines) + "\n", encoding="ascii", newline="\n")


def write_global_pose(path: Path, selected: list[dict]) -> None:
    lines = [f"FrameSize {len(selected)}"]
    for index, image in enumerate(selected):
        rotation = qvec_to_rotation(image["qvec"])
        tvec = image["tvec"]
        lines.extend([f"id {index}", "R"])
        lines.append(
            "[" + ", ".join(f"{value:.17g}" for value in rotation[0]) + ";"
            + "\n " + ", ".join(f"{value:.17g}" for value in rotation[1]) + ";"
            + "\n " + ", ".join(f"{value:.17g}" for value in rotation[2]) + "]"
        )
        lines.extend(["t", "[" + ", ".join(f"{value:.17g}" for value in tvec) + "]"])
    path.write_text("\n".join(lines) + "\n", encoding="ascii", newline="\n")


def write_features(path: Path, selected: list[dict], camera: dict, model: str, params: tuple[float, ...]) -> None:
    lines = ["FeatureTextVersion 3", f"FrameSize {len(selected)}"]
    for index, image in enumerate(selected):
        lines.extend([
            f"fid {index}",
            f"camera {model} {camera['width']} {camera['height']} {len(params)} "
            + " ".join(f"{value:.17g}" for value in params),
            f"kpSize {len(image.get('keypoints', image['observations']))}",
        ])
        lines.append(" ".join(
            f"{point[0]:.9g} {point[1]:.9g}"
            for point in image.get("keypoints", [observation[1] for observation in image["observations"]])
        ))
    path.write_text("\n".join(lines) + "\n", encoding="ascii", newline="\n")


def make_pairs(selected: list[dict], tracks: dict[int, dict[int, tuple[int, np.ndarray, int]]],
               id_to_frame: dict[int, int], min_shared: int, pair_window: int) -> list[tuple[int, int, list[tuple[int, int]]]]:
    pairs: dict[tuple[int, int], list[tuple[int, int]]] = defaultdict(list)
    for observations in tracks.values():
        frames = sorted((id_to_frame[image_id], observation[0])
                        for image_id, observation in observations.items()
                        if image_id in id_to_frame)
        for left_index, (frame_a, point_a) in enumerate(frames):
            for frame_b, point_b in frames[left_index + 1:]:
                if pair_window > 0 and frame_b - frame_a > pair_window:
                    break
                pairs[(frame_a, frame_b)].append((point_a, point_b))
    result = []
    for key in sorted(pairs):
        matches = pairs[key]
        if len(matches) >= min_shared:
            result.append((key[0], key[1], matches))
    return result


def remap_database_pairs(raw_pairs: list[tuple[int, int, list[tuple[int, int]]]],
                         id_to_frame: dict[int, int], min_shared: int,
                         pair_window: int) -> list[tuple[int, int, list[tuple[int, int]]]]:
    result = []
    for image_a, image_b, matches in raw_pairs:
        if image_a not in id_to_frame or image_b not in id_to_frame or len(matches) < min_shared:
            continue
        frame_a, frame_b = id_to_frame[image_a], id_to_frame[image_b]
        if frame_a > frame_b:
            frame_a, frame_b = frame_b, frame_a
            matches = [(right, left) for left, right in matches]
        if pair_window > 0 and frame_b - frame_a > pair_window:
            continue
        result.append((frame_a, frame_b, matches))
    result.sort(key=lambda item: (item[0], item[1]))
    return result


def write_matches(path: Path, pairs: list[tuple[int, int, list[tuple[int, int]]]]) -> None:
    lines = ["RawMatchTextVersion 2", f"PairSize {len(pairs)}"]
    for frame_a, frame_b, matches in pairs:
        lines.extend([f"id1 {frame_a} id2 {frame_b}", f"matchSize {len(matches)}"])
        lines.extend(f"{point_a} {point_b}" for point_a, point_b in matches)
    path.write_text("\n".join(lines) + "\n", encoding="ascii", newline="\n")


def write_ply(path: Path, points: np.ndarray, colors: np.ndarray) -> None:
    with path.open("w", encoding="ascii", newline="\n") as stream:
        stream.write("ply\nformat ascii 1.0\n")
        stream.write(f"element vertex {len(points)}\n")
        stream.write("property float x\nproperty float y\nproperty float z\n")
        stream.write("property uchar red\nproperty uchar green\nproperty uchar blue\n")
        stream.write("element face 0\nproperty list uchar int vertex_indices\nend_header\n")
        for point, color in zip(points, colors):
            stream.write("%.9g %.9g %.9g %d %d %d\n" % (*point, *color))


def read_ply(path: Path) -> np.ndarray:
    lines = path.read_text(encoding="ascii").splitlines()
    end = lines.index("end_header")
    count = next(int(line.split()[-1]) for line in lines[:end] if line.startswith("element vertex "))
    return np.asarray([[float(value) for value in lines[end + 1 + i].split()[:3]] for i in range(count)])


def read_project_poses(path: Path) -> list[tuple[np.ndarray, np.ndarray]]:
    lines = path.read_text(encoding="ascii").splitlines()
    poses = []
    index = 0
    while index < len(lines):
        if not lines[index].startswith("id "):
            index += 1
            continue
        index += 2  # id and R
        matrix_rows = []
        while len(matrix_rows) < 3:
            values = [float(token.strip("[,;")) for token in lines[index].replace(",", " ").replace(";", " ").replace("[", " ").replace("]", " ").split()]
            if len(values) >= 3:
                matrix_rows.append(values[:3])
            index += 1
        if index < len(lines) and lines[index].strip() == "t":
            index += 1
        translation = []
        while len(translation) < 3:
            values = [float(token.strip("[,;")) for token in lines[index].replace(",", " ").replace(";", " ").replace("[", " ").replace("]", " ").split()]
            translation.extend(values)
            index += 1
        poses.append((np.asarray(matrix_rows), np.asarray(translation[:3])))
    return poses


def pose_summary(path: Path, selected: list[dict]) -> dict:
    if not path.is_file():
        return {"available": False}
    estimated = read_project_poses(path)
    if len(estimated) != len(selected):
        return {"available": False, "pose_count": len(estimated), "expected": len(selected)}
    reference = [(qvec_to_rotation(image["qvec"]), image["tvec"]) for image in selected]
    def center(pose: tuple[np.ndarray, np.ndarray]) -> np.ndarray:
        return -pose[0].T @ pose[1]
    def rotation_error(a: np.ndarray, b: np.ndarray) -> float:
        cosine = np.clip((np.trace(a @ b.T) - 1.0) * 0.5, -1.0, 1.0)
        return float(np.degrees(np.arccos(cosine)))
    center_errors = np.asarray([np.linalg.norm(center(a) - center(b)) for a, b in zip(estimated, reference)])
    rotation_errors = np.asarray([rotation_error(a[0], b[0]) for a, b in zip(estimated, reference)])
    relative_rotation_errors = []
    translation_direction_errors = []
    for index in range(1, len(estimated)):
        ea, eb = estimated[index - 1], estimated[index]
        ra, rb = reference[index - 1], reference[index]
        estimated_relative_r = eb[0] @ ea[0].T
        reference_relative_r = rb[0] @ ra[0].T
        estimated_relative_t = eb[1] - estimated_relative_r @ ea[1]
        reference_relative_t = rb[1] - reference_relative_r @ ra[1]
        relative_rotation_errors.append(rotation_error(estimated_relative_r, reference_relative_r))
        if np.linalg.norm(estimated_relative_t) > 1e-12 and np.linalg.norm(reference_relative_t) > 1e-12:
            cosine = np.clip(np.dot(estimated_relative_t, reference_relative_t) /
                             (np.linalg.norm(estimated_relative_t) * np.linalg.norm(reference_relative_t)), -1.0, 1.0)
            translation_direction_errors.append(float(np.degrees(np.arccos(cosine))))
    return {
        "available": True,
        "pose_count": len(estimated),
        "center_error_median": float(np.median(center_errors)),
        "center_error_p95": float(np.percentile(center_errors, 95)),
        "center_error_rmse": float(np.sqrt(np.mean(center_errors ** 2))),
        "rotation_error_median_deg": float(np.median(rotation_errors)),
        "rotation_error_p95_deg": float(np.percentile(rotation_errors, 95)),
        "relative_rotation_error_median_deg": float(np.median(relative_rotation_errors)),
        "relative_rotation_error_p95_deg": float(np.percentile(relative_rotation_errors, 95)),
        "relative_translation_direction_error_median_deg": float(np.median(translation_direction_errors)) if translation_direction_errors else None,
        "relative_translation_direction_error_p95_deg": float(np.percentile(translation_direction_errors, 95)) if translation_direction_errors else None,
    }


def prior_pose_summary(path: Path, selected: list[dict], prior_root: Path) -> dict:
    """Compare optimized global poses against the selected prior Tcws poses."""
    if not path.is_file():
        return {"available": False}
    estimated = read_project_poses(path)
    if len(estimated) != len(selected):
        return {"available": False, "pose_count": len(estimated), "expected": len(selected)}
    reference = [read_tcw_pose(
        prior_root / "Tcws" / f"tcw_{int(image['source_frame']) - 1}.txt")
        for image in selected]

    def center(pose):
        return -pose[0].T @ pose[1]

    def rotation_error(a, b):
        cosine = np.clip((np.trace(a @ b.T) - 1.0) * 0.5, -1.0, 1.0)
        return float(np.degrees(np.arccos(cosine)))

    center_errors = np.asarray([
        np.linalg.norm(center(a) - center(b)) for a, b in zip(estimated, reference)])
    rotation_errors = np.asarray([
        rotation_error(a[0], b[0]) for a, b in zip(estimated, reference)])
    return {
        "available": True,
        "pose_count": len(estimated),
        "center_error_median": float(np.median(center_errors)),
        "center_error_p95": float(np.percentile(center_errors, 95)),
        "center_error_rmse": float(np.sqrt(np.mean(center_errors ** 2))),
        "rotation_error_median_deg": float(np.median(rotation_errors)),
        "rotation_error_p95_deg": float(np.percentile(rotation_errors, 95)),
        "rotation_error_rmse_deg": float(np.sqrt(np.mean(rotation_errors ** 2))),
    }


def export_pair_essential_matrices(
    epipolar_path: Path,
    initial_pose_path: Path,
    optimized_pose_path: Path,
    output_path: Path,
) -> int:
    """Export normalized E=[t]xR for each filtered pair before/after optimization."""
    pair_ids = []
    tokens = epipolar_path.read_text(encoding="ascii").split()
    for index, token in enumerate(tokens[:-3]):
        if token == "id1" and tokens[index + 2] == "id2":
            pair_ids.append((int(tokens[index + 1]), int(tokens[index + 3])))
    initial = read_project_poses(initial_pose_path)
    optimized = read_project_poses(optimized_pose_path)
    if len(initial) != len(optimized):
        raise ValueError("initial/optimized pose count mismatch")

    def essential(poses, frame_a, frame_b):
        ra, ta = poses[frame_a]
        rb, tb = poses[frame_b]
        rotation = rb @ ra.T
        translation = tb - rotation @ ta
        norm = float(np.linalg.norm(translation))
        if norm > 1e-12:
            translation = translation / norm
        skew = np.array([
            [0.0, -translation[2], translation[1]],
            [translation[2], 0.0, -translation[0]],
            [-translation[1], translation[0], 0.0],
        ])
        return rotation, translation, skew @ rotation

    output_path.parent.mkdir(parents=True, exist_ok=True)
    with output_path.open("w", encoding="ascii", newline="\n") as stream:
        stream.write("# frame_a frame_b initial_R(9) initial_t(3) initial_E(9) optimized_R(9) optimized_t(3) optimized_E(9)\n")
        for frame_a, frame_b in pair_ids:
            initial_r, initial_t, initial_e = essential(initial, frame_a, frame_b)
            optimized_r, optimized_t, optimized_e = essential(optimized, frame_a, frame_b)
            values = np.concatenate([
                initial_r.reshape(-1), initial_t, initial_e.reshape(-1),
                optimized_r.reshape(-1), optimized_t, optimized_e.reshape(-1),
            ])
            stream.write(f"{frame_a} {frame_b} " + " ".join(f"{value:.17g}" for value in values) + "\n")
    return len(pair_ids)


def point_summary(current_path: Path, reference: np.ndarray) -> dict:
    if not current_path.is_file() or len(reference) == 0:
        return {"current_points": 0, "reference_points": int(len(reference))}
    current = read_ply(current_path)
    try:
        from scipy.spatial import cKDTree
    except ImportError:
        return {"current_points": int(len(current)), "reference_points": int(len(reference)),
                "error": "scipy is required for point distances"}
    current_to_reference = cKDTree(reference).query(current, workers=-1)[0]
    reference_to_current = cKDTree(current).query(reference, workers=-1)[0]
    return {
        "current_points": int(len(current)),
        "reference_points": int(len(reference)),
        "current_to_colmap_median": float(np.median(current_to_reference)),
        "current_to_colmap_p95": float(np.percentile(current_to_reference, 95)),
        "colmap_to_current_median": float(np.median(reference_to_current)),
        "colmap_to_current_p95": float(np.percentile(reference_to_current, 95)),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dataset", type=Path, required=True, help="COLMAP dataset root")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--binary", type=Path, help="sparse_reconstruction.exe")
    parser.add_argument("--camera-prefix", default="cam0")
    parser.add_argument("--max-frames", type=int, default=200)
    parser.add_argument("--min-shared", type=int, default=80)
    parser.add_argument("--pair-window", type=int, default=0, help="0 means all frame pairs")
    parser.add_argument("--match-table", choices=("two_view_geometries", "matches", "bin_tracks"),
                        default="two_view_geometries",
                        help="COLMAP pair table or images.bin shared POINT3D tracks")
    parser.add_argument("--camera-model", choices=("auto", "pinhole", "fisheye"), default="auto")
    parser.add_argument("--pose-source", choices=("colmap", "prior"), default="colmap",
                        help="poses written to prepared rt_*.txt (default: COLMAP; prior uses dataset/Tcws)")
    parser.add_argument("--epipolar-only", action="store_true",
                        help="filter matches, then run current fish-eye epipolar pose optimization from the selected initial poses")
    parser.add_argument("--skip-run", action="store_true")
    args = parser.parse_args()

    sparse = args.dataset / "sparse" / "0"
    cameras = read_cameras(sparse / "cameras.bin")
    images, tracks = read_images(sparse / "images.bin", args.camera_prefix, args.max_frames)
    points = read_points(sparse / "points3D.bin") if (sparse / "points3D.bin").is_file() else {}
    selected = selected_images(images, args.camera_prefix, args.max_frames)
    if len(selected) < 2:
        raise RuntimeError(f"found only {len(selected)} selected images")
    camera_ids = {image["camera_id"] for image in selected}
    if len(camera_ids) != 1:
        raise RuntimeError(f"selected images use multiple cameras: {sorted(camera_ids)}")
    camera = cameras[next(iter(camera_ids))]
    model, params = project_camera(camera, args.camera_model)

    prepared = args.output / "dataset"
    run_dir = args.output / "run"
    prepared.mkdir(parents=True, exist_ok=True)
    run_dir.mkdir(parents=True, exist_ok=True)
    for index, image in enumerate(selected):
        if args.pose_source == "prior":
            # COLMAP frame_0001 corresponds to the dataset's Tcws/tcw_0.
            copy_prior_pose(prepared / f"rt_{index}.txt", args.dataset,
                            int(image["source_frame"]) - 1)
        else:
            write_pose(prepared / f"rt_{index}.txt", image)
    (prepared / "cam_0.txt").write_text(
        f"model = {model}\nparams = " + " ".join(f"{value:.17g}" for value in params) + "\n",
        encoding="ascii", newline="\n",
    )
    id_to_frame = {image["image_id"]: index for index, image in enumerate(selected)}
    database_path = args.dataset / "database.db"
    match_source = "images.bin shared POINT3D tracks"
    if args.match_table == "bin_tracks":
        pairs = make_pairs(selected, tracks, id_to_frame, args.min_shared, args.pair_window)
        match_source = "images.bin shared POINT3D tracks"
    elif database_path.is_file():
        database_keypoints, database_pairs = read_database_matches(
            database_path, set(id_to_frame), verified=args.match_table == "two_view_geometries")
        if len(database_keypoints) != len(selected):
            missing = sorted(set(id_to_frame) - set(database_keypoints))
            raise RuntimeError(f"database.db has no keypoints for {len(missing)} selected images; first={missing[:3]}")
        for image in selected:
            image["keypoints"] = database_keypoints[image["image_id"]]
        pairs = remap_database_pairs(database_pairs, id_to_frame, args.min_shared, args.pair_window)
        match_source = f"database.db {args.match_table}"
    else:
        pairs = make_pairs(selected, tracks, id_to_frame, args.min_shared, args.pair_window)
    write_features(run_dir / "features.txt", selected, camera, model, params)
    write_matches(run_dir / "rawmatches.txt", pairs)
    if args.pose_source == "prior":
        write_prior_global_pose(run_dir / "globalPoses_prior.txt", selected, args.dataset)
        write_prior_global_pose(run_dir / "globalPose.txt", selected, args.dataset)
    else:
        write_global_pose(run_dir / "globalPose.txt", selected)

    reference_points = np.asarray([value[0] for point_id, value in points.items()
                                   if any(image_id in id_to_frame for image_id in tracks.get(point_id, {}))])
    write_ply(run_dir / "colmap_first_frames_points.ply", reference_points,
              np.tile(np.array([[30, 220, 255]], dtype=np.uint8), (len(reference_points), 1)))

    command = None
    if not args.skip_run:
        binary = args.binary or (Path(__file__).resolve().parents[2] / "build" / "bin" / "Release" / "sparse_reconstruction.exe")
        if not binary.is_file():
            raise FileNotFoundError(f"sparse reconstruction executable not found: {binary}")
        filter_command = [str(binary.resolve()), "--lightglue-results", "--dataset", str(prepared.resolve()),
                          "--output-dir", str(run_dir.resolve()), "--no-mesh", "--camera-model", model]
        if args.epipolar_only:
            filter_command.append("--reconstruct-only")
            subprocess.run(filter_command, check=True)
            initial_pose = run_dir / "globalPoses_prior.txt" if args.pose_source == "prior" else run_dir / "globalPose.txt"
            optimize_command = [str(binary.resolve()), "--epipolar-only", "--dataset", str(prepared.resolve()),
                                "--output-dir", str(run_dir.resolve()), "--no-mesh", "--camera-model", model,
                                "--epipolar-initial-poses", str(initial_pose.resolve())]
            subprocess.run(optimize_command, check=True)
            command = [filter_command, optimize_command]
        else:
            subprocess.run(filter_command, check=True)
            command = filter_command

    essential_export = None
    if args.epipolar_only and (run_dir / "globalPoses_epipolar_optimized.txt").is_file():
        essential_export = run_dir / "essential_matrices_prior_optimized.txt"
        export_pair_essential_matrices(
            run_dir / "epipolar.txt",
            run_dir / ("globalPoses_prior.txt" if args.pose_source == "prior" else "globalPose.txt"),
            run_dir / "globalPoses_epipolar_optimized.txt",
            essential_export,
        )

    summary = {
        "dataset": str(args.dataset.resolve()),
        "selected_images": len(selected),
        "camera_prefix": args.camera_prefix,
        "camera_model": model,
        "camera_id": next(iter(camera_ids)),
        "source_frame_first": selected[0]["source_frame"],
        "source_frame_last": selected[-1]["source_frame"],
        "min_shared": args.min_shared,
        "pair_window": args.pair_window,
        "match_table": args.match_table,
        "pose_source": args.pose_source,
        "pairs_before_current_filter": len(pairs),
        "match_source": match_source,
        "shared_track_observations": int(sum(len(value) for value in tracks.values())),
        "colmap_points_in_selected_frames": int(len(reference_points)),
        "command": command,
        "essential_matrices": str(essential_export) if essential_export else None,
        "pose_comparison": pose_summary(
            run_dir / ("globalPoses_epipolar_optimized.txt" if args.epipolar_only else "globalPoses3.txt"),
            selected),
        "pose_comparison_to_prior": prior_pose_summary(
            run_dir / ("globalPoses_epipolar_optimized.txt" if args.epipolar_only else "globalPoses3.txt"),
            selected, args.dataset),
        "point_comparison": point_summary(run_dir / "pointsAfterOptimize_pose_aligned.ply", reference_points),
    }
    (args.output / "summary.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(summary, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
