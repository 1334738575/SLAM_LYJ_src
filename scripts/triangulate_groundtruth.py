#!/usr/bin/env python3
"""Triangulate matched image points with ground-truth poses.

The sparse_reconstruction feature/match dump contains image coordinates and
match indices, while the prepared dataset contains ``rt_<id>.txt`` world to
camera poses.  This tool combines them into a metric point cloud without a
mesh.  Open3D is optional and is only required when ``--mesh`` is requested.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import numpy as np
from fisheye_geometry import project_points, unproject_pixels


def read_features(path: Path) -> tuple[str, np.ndarray, list[np.ndarray]]:
    lines = path.read_text(encoding="utf-8").splitlines()
    if len(lines) < 2 or not lines[0].startswith("FeatureTextVersion"):
        raise ValueError(f"invalid feature file: {path}")
    frame_count = int(lines[1].split()[1])
    cameras: list[tuple[str, np.ndarray]] = []
    keypoints: list[np.ndarray | None] = [None] * frame_count
    index = 2
    while index < len(lines):
        if not lines[index].startswith("fid "):
            index += 1
            continue
        frame_id = int(lines[index].split()[1])
        camera_tokens = lines[index + 1].split()
        if camera_tokens[0] != "camera":
            raise ValueError(f"missing camera record for frame {frame_id}")
        model = camera_tokens[1]
        parameter_count = int(camera_tokens[4])
        params = np.asarray([float(v) for v in camera_tokens[5:]], dtype=np.float64)
        if params.size != parameter_count:
            raise ValueError(f"invalid camera parameter count for frame {frame_id}")
        if index + 2 >= len(lines) or not lines[index + 2].startswith("kpSize "):
            raise ValueError(f"missing keypoint count for frame {frame_id}")
        count = int(lines[index + 2].split()[1])
        # Current exporters write all coordinates for a frame on one line,
        # while older dumps used one keypoint per line.  Consume numeric
        # tokens until the declared 2*count coordinates are available.
        coordinate_values = []
        cursor = index + 3
        while len(coordinate_values) < 2 * count and cursor < len(lines):
            values = lines[cursor].split()
            if values and values[0] in {"fid", "camera", "kpSize"}:
                break
            try:
                coordinate_values.extend(float(value) for value in values)
            except ValueError as error:
                raise ValueError(f"invalid keypoint in frame {frame_id}") from error
            cursor += 1
        if len(coordinate_values) != 2 * count:
            raise ValueError(f"invalid keypoint count for frame {frame_id}")
        points = list(zip(coordinate_values[0::2], coordinate_values[1::2]))
        if frame_id < 0 or frame_id >= frame_count:
            raise ValueError(f"invalid keypoint section for frame {frame_id}")
        keypoints[frame_id] = np.asarray(points, dtype=np.float64)
        cameras.append((model, params))
        index = cursor
    if any(points is None for points in keypoints) or not cameras:
        raise ValueError("feature file does not contain all frames")
    model, params = cameras[0]
    for other_model, other_params in cameras[1:]:
        if other_model != model or not np.allclose(other_params, params):
            raise ValueError("per-frame camera models or parameters differ")
    return model, params, [points for points in keypoints if points is not None]


def read_matches(path: Path) -> list[tuple[int, int, int, int]]:
    lines = path.read_text(encoding="utf-8").splitlines()
    if len(lines) < 2 or not lines[0].startswith("RawMatchTextVersion"):
        raise ValueError(f"invalid raw match file: {path}")
    pair_count = int(lines[1].split()[1])
    pairs: list[tuple[int, int, int, int]] = []
    index = 2
    for _ in range(pair_count):
        if index >= len(lines) or not lines[index].startswith("id1 "):
            raise ValueError(f"invalid pair record near line {index + 1}")
        id_tokens = lines[index].split()
        id1, id2 = int(id_tokens[1]), int(id_tokens[3])
        size_tokens = lines[index + 1].split()
        if size_tokens[0] != "matchSize":
            raise ValueError(f"missing match size near line {index + 2}")
        match_count = int(size_tokens[1])
        for row in lines[index + 2:index + 2 + match_count]:
            query, train = (int(value) for value in row.split()[:2])
            pairs.append((id1, id2, query, train))
        index += 2 + match_count
    return pairs


def read_pose(path: Path) -> np.ndarray:
    pose = np.eye(4, dtype=np.float64)
    rows = [[float(value) for value in line.split()]
            for line in path.read_text(encoding="utf-8").splitlines()
            if line.strip()]
    if len(rows) == 3 and all(len(row) == 4 for row in rows):
        pose[:3] = np.asarray(rows, dtype=np.float64)
        return pose
    # The C++ tex readers also accept three rotation rows followed by a
    # separate translation row.
    if len(rows) == 4 and all(len(row) == 3 for row in rows):
        values = np.asarray(rows, dtype=np.float64)
        pose[:3, :3] = values[:3]
        pose[:3, 3] = values[3]
        return pose
    if len(rows) == 6 and all(len(row) == 3 for row in rows[:3]) and all(len(row) == 1 for row in rows[3:]):
        pose[:3, :3] = np.asarray(rows[:3], dtype=np.float64)
        pose[:3, 3] = np.asarray([row[0] for row in rows[3:]], dtype=np.float64)
        return pose
    flat = np.asarray(rows, dtype=np.float64).reshape(-1)
    if flat.size == 12:
        pose[:3, :3] = flat[:9].reshape(3, 3)
        pose[:3, 3] = flat[9:12]
        return pose
    raise ValueError(f"expected a 3x4 or 3+1 pose in {path}, got {values.shape}")


def fisheye_ray(u: float, v: float, params: np.ndarray) -> np.ndarray:
    return unproject_pixels(np.array([u, v]), params)


def pinhole_ray(u: float, v: float, params: np.ndarray) -> np.ndarray:
    fx, fy, cx, cy = params[:4]
    ray = np.array([(u - cx) / fx, (v - cy) / fy, 1.0], dtype=np.float64)
    return ray / np.linalg.norm(ray)


def project_fisheye(point: np.ndarray, params: np.ndarray) -> np.ndarray:
    return project_points(point, params)


def project_pinhole(point: np.ndarray, params: np.ndarray) -> np.ndarray:
    fx, fy, cx, cy = params[:4]
    if abs(float(point[2])) <= 1e-12:
        return np.array([np.inf, np.inf], dtype=np.float64)
    return np.array([fx * point[0] / point[2] + cx,
                     fy * point[1] / point[2] + cy], dtype=np.float64)


def triangulate_pair(uv1: np.ndarray, uv2: np.ndarray, tcw1: np.ndarray,
                     tcw2: np.ndarray, model: str, params: np.ndarray) -> tuple[np.ndarray, float] | None:
    ray_fn = fisheye_ray if model == "fisheye" else pinhole_ray
    project_fn = project_fisheye if model == "fisheye" else project_pinhole
    rays = [ray_fn(float(uv1[0]), float(uv1[1]), params),
            ray_fn(float(uv2[0]), float(uv2[1]), params)]
    if not np.all(np.isfinite(rays)):
        return None
    centers = []
    directions = []
    for pose, ray in zip((tcw1, tcw2), rays):
        rotation = pose[:3, :3]
        centers.append(-rotation.T @ pose[:3, 3])
        directions.append(rotation.T @ ray)
    blocks = [np.eye(3) - direction[:, None] @ direction[None, :] for direction in directions]
    matrix = np.vstack(blocks)
    rhs = np.concatenate([block @ center for block, center in zip(blocks, centers)])
    point, _, _, _ = np.linalg.lstsq(matrix, rhs, rcond=None)
    if not np.all(np.isfinite(point)):
        return None
    errors = []
    for pose, observed, ray in zip((tcw1, tcw2), (uv1, uv2), rays):
        camera_point = pose[:3, :3] @ point + pose[:3, 3]
        if np.linalg.norm(camera_point) <= 1e-9:
            return None
        if model == "pinhole" and camera_point[2] <= 1e-9:
            return None
        projected = project_fn(camera_point, params)
        if not np.all(np.isfinite(projected)) or np.dot(camera_point, ray) <= 0:
            return None
        errors.append(float(np.linalg.norm(projected - observed)))
    return point, max(errors)


def write_ply(path: Path, points: np.ndarray) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="ascii", newline="\n") as handle:
        handle.write("ply\nformat ascii 1.0\n")
        handle.write(f"element vertex {len(points)}\n")
        handle.write("property float x\nproperty float y\nproperty float z\n")
        handle.write("element face 0\nproperty list uchar int vertex_indices\nend_header\n")
        for point in points:
            handle.write(f"{point[0]:.9g} {point[1]:.9g} {point[2]:.9g}\n")


def poisson_mesh(points: np.ndarray, path: Path, depth: int) -> None:
    try:
        import open3d as o3d
    except ModuleNotFoundError as error:
        raise RuntimeError("mesh extraction requires open3d; install it with `python -m pip install open3d`") from error
    cloud = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(points))
    if len(points) < 10:
        raise RuntimeError("at least 10 triangulated points are required for mesh extraction")
    extent = np.ptp(points, axis=0)
    radius = max(float(np.linalg.norm(extent)) * 0.02, 1e-3)
    cloud.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=radius, max_nn=30))
    cloud.orient_normals_consistent_tangent_plane(min(30, len(points) - 1))
    mesh, density = o3d.geometry.TriangleMesh.create_from_point_cloud_poisson(cloud, depth=depth)
    density = np.asarray(density)
    if density.size:
        keep = density >= np.quantile(density, 0.02)
        mesh.remove_vertices_by_mask(~keep)
    mesh.remove_degenerate_triangles()
    mesh.remove_duplicated_triangles()
    mesh.remove_duplicated_vertices()
    mesh.remove_unreferenced_vertices()
    path.parent.mkdir(parents=True, exist_ok=True)
    if not o3d.io.write_triangle_mesh(str(path), mesh):
        raise RuntimeError(f"failed to write mesh: {path}")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dataset", type=Path, required=True,
                        help="prepared dataset containing rt_<id>.txt")
    parser.add_argument("--features", type=Path, required=True)
    parser.add_argument("--rawmatches", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True, help="output point-cloud PLY")
    parser.add_argument("--mesh", type=Path, help="optional Open3D Poisson mesh output")
    parser.add_argument("--max-error", type=float, default=2.5,
                        help="maximum reprojection error in pixels")
    parser.add_argument("--voxel-size", type=float, default=0.01,
                        help="voxel size in dataset units for point deduplication")
    parser.add_argument("--poisson-depth", type=int, default=9)
    parser.add_argument("--json", type=Path)
    args = parser.parse_args()
    if args.max_error <= 0 or args.voxel_size < 0:
        parser.error("--max-error must be positive and --voxel-size must be non-negative")

    model, params, keypoints = read_features(args.features)
    if model not in {"fisheye", "pinhole"} or params.size != (8 if model == "fisheye" else 4):
        parser.error("expected FeatureTextVersion 3 fisheye or pinhole features")
    matches = read_matches(args.rawmatches)
    poses = [read_pose(args.dataset / f"rt_{frame_id}.txt") for frame_id in range(len(keypoints))]
    accepted: list[np.ndarray] = []
    rejected = 0
    for id1, id2, query, train in matches:
        if id1 < 0 or id2 < 0 or id1 >= len(keypoints) or id2 >= len(keypoints):
            rejected += 1
            continue
        if query < 0 or train < 0 or query >= len(keypoints[id1]) or train >= len(keypoints[id2]):
            rejected += 1
            continue
        result = triangulate_pair(keypoints[id1][query], keypoints[id2][train],
                                  poses[id1], poses[id2], model, params)
        if result is None or result[1] > args.max_error:
            rejected += 1
            continue
        accepted.append(result[0])
    if not accepted:
        parser.error("no matches passed triangulation and reprojection checks")

    points = np.asarray(accepted, dtype=np.float64)
    if args.voxel_size > 0:
        keys = np.floor(points / args.voxel_size).astype(np.int64)
        _, unique_indices = np.unique(keys, axis=0, return_index=True)
        points = points[np.sort(unique_indices)]
    write_ply(args.output, points)
    if args.mesh:
        poisson_mesh(points, args.mesh, args.poisson_depth)
    report = {
        "camera_model": model,
        "frames": len(keypoints),
        "input_matches": len(matches),
        "accepted_matches": len(accepted),
        "rejected_matches": rejected,
        "points_after_voxel_dedup": len(points),
        "max_reprojection_error_px": args.max_error,
        "voxel_size": args.voxel_size,
    }
    print(json.dumps(report, indent=2, ensure_ascii=True))
    if args.json:
        args.json.parent.mkdir(parents=True, exist_ok=True)
        args.json.write_text(json.dumps(report, indent=2, ensure_ascii=True) + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
