"""Compare an aligned reconstruction point cloud with a COLMAP sparse map."""

from __future__ import annotations

import argparse
import struct
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree


def read_exact(stream, size: int) -> bytes:
    data = stream.read(size)
    if len(data) != size:
        raise ValueError("truncated COLMAP binary file")
    return data


def read_selected_image_ids(path: Path, max_frames: int) -> set[int]:
    selected: set[int] = set()
    with path.open("rb") as stream:
        image_count = struct.unpack("<Q", read_exact(stream, 8))[0]
        for _ in range(image_count):
            image_id = struct.unpack("<I", read_exact(stream, 4))[0]
            stream.seek(32 + 24 + 4, 1)
            name_bytes = bytearray()
            while True:
                value = read_exact(stream, 1)
                if value == b"\0":
                    break
                name_bytes.extend(value)
            name = name_bytes.decode("utf-8").replace("\\", "/")
            point_count = struct.unpack("<Q", read_exact(stream, 8))[0]
            stream.seek(24 * point_count, 1)
            stem = Path(name).stem
            if (name.startswith("cam0/") or name.startswith("cam1/")) and stem.startswith("frame_"):
                frame = int(stem.split("_")[-1]) - 1
                if 0 <= frame < max_frames:
                    selected.add(image_id)
    return selected


def read_colmap_points(path: Path, selected_images: set[int], min_selected_observations: int):
    points = []
    colors = []
    errors = []
    selected_support = []
    total_support = []
    with path.open("rb") as stream:
        point_count = struct.unpack("<Q", read_exact(stream, 8))[0]
        for _ in range(point_count):
            struct.unpack("<Q", read_exact(stream, 8))[0]
            xyz = struct.unpack("<3d", read_exact(stream, 24))
            rgb = struct.unpack("<3B", read_exact(stream, 3))
            error = struct.unpack("<d", read_exact(stream, 8))[0]
            track_length = struct.unpack("<Q", read_exact(stream, 8))[0]
            support = 0
            for _ in range(track_length):
                image_id, _ = struct.unpack("<II", read_exact(stream, 8))
                if image_id in selected_images:
                    support += 1
            if support >= min_selected_observations:
                points.append(xyz)
                colors.append(rgb)
                errors.append(error)
                selected_support.append(support)
                total_support.append(track_length)
    return (
        np.asarray(points, dtype=np.float64),
        np.asarray(colors, dtype=np.uint8),
        np.asarray(errors, dtype=np.float64),
        np.asarray(selected_support, dtype=np.int32),
        np.asarray(total_support, dtype=np.int32),
    )


def read_ply(path: Path):
    with path.open() as stream:
        vertex_count = None
        for line in stream:
            if line.startswith("element vertex "):
                vertex_count = int(line.split()[-1])
            if line.strip() == "end_header":
                break
        if vertex_count is None:
            raise ValueError(f"missing vertex count: {path}")
        points = []
        colors = []
        for _ in range(vertex_count):
            fields = stream.readline().split()
            points.append([float(value) for value in fields[:3]])
            colors.append([int(value) for value in fields[3:6]])
    return np.asarray(points), np.asarray(colors, dtype=np.uint8)


def write_ply(path: Path, points: np.ndarray, colors: np.ndarray) -> None:
    with path.open("w", newline="\n") as stream:
        stream.write("ply\nformat ascii 1.0\n")
        stream.write(f"element vertex {len(points)}\n")
        stream.write("property float x\nproperty float y\nproperty float z\n")
        stream.write("property uchar red\nproperty uchar green\nproperty uchar blue\n")
        stream.write("element face 0\nproperty list uchar int vertex_indices\nend_header\n")
        for point, color in zip(points, colors):
            stream.write("%.9g %.9g %.9g %d %d %d\n" % (*point, *color))


def distance_summary(name: str, distances: np.ndarray) -> list[str]:
    percentiles = np.percentile(distances, [25, 50, 75, 90, 95, 99, 100])
    lines = [f"{name}_count {len(distances)}"]
    lines.append(
        f"{name}_distance_p25_p50_p75_p90_p95_p99_max "
        + " ".join(f"{value:.9g}" for value in percentiles)
    )
    for threshold in (0.05, 0.1, 0.2, 0.5, 1.0):
        lines.append(f"{name}_within_{threshold:g} {np.mean(distances <= threshold):.9g}")
    return lines


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--reconstruction-ply", type=Path, required=True)
    parser.add_argument("--colmap-model", type=Path, required=True)
    parser.add_argument("--max-frames", type=int, default=200)
    parser.add_argument("--min-colmap-observations", type=int, default=3)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)

    image_ids = read_selected_image_ids(args.colmap_model / "images.bin", args.max_frames)
    colmap_points, colmap_colors, errors, selected_support, total_support = read_colmap_points(
        args.colmap_model / "points3D.bin", image_ids, args.min_colmap_observations
    )
    reconstruction_points, reconstruction_colors = read_ply(args.reconstruction_ply)
    if len(colmap_points) == 0 or len(reconstruction_points) == 0:
        raise RuntimeError("both maps must contain points")

    reconstruction_to_colmap = cKDTree(colmap_points).query(
        reconstruction_points, workers=-1)[0]
    colmap_to_reconstruction = cKDTree(reconstruction_points).query(
        colmap_points, workers=-1)[0]

    write_ply(args.output / "colmap_first_frames_points.ply", colmap_points, colmap_colors)
    overlay_points = np.vstack([reconstruction_points, colmap_points])
    overlay_colors = np.vstack([
        np.tile(np.array([[255, 45, 45]], dtype=np.uint8), (len(reconstruction_points), 1)),
        np.tile(np.array([[30, 220, 255]], dtype=np.uint8), (len(colmap_points), 1)),
    ])
    write_ply(args.output / "overlay_current_red_colmap_cyan.ply", overlay_points, overlay_colors)

    lines = [
        f"selected_colmap_images {len(image_ids)}",
        f"min_colmap_selected_observations {args.min_colmap_observations}",
        f"colmap_points {len(colmap_points)}",
        f"reconstruction_points {len(reconstruction_points)}",
        f"colmap_reprojection_error_median {np.median(errors):.9g}",
        f"colmap_selected_support_median {np.median(selected_support):.9g}",
        f"colmap_total_support_median {np.median(total_support):.9g}",
    ]
    lines += distance_summary("reconstruction_to_colmap", reconstruction_to_colmap)
    lines += distance_summary("colmap_to_reconstruction", colmap_to_reconstruction)
    (args.output / "summary.txt").write_text("\n".join(lines) + "\n", encoding="ascii")
    print(f"current={len(reconstruction_points)} colmap={len(colmap_points)} "
          f"current_to_colmap_median={np.median(reconstruction_to_colmap):.6g} "
          f"output={args.output}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
