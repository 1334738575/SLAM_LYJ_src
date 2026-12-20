#!/usr/bin/env python3
"""Evaluate sparse fisheye relative poses against per-frame ground truth."""

from __future__ import annotations

import argparse
import json
import re
from pathlib import Path

import numpy as np


FLOAT_PATTERN = re.compile(r"[-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?")


def parse_numbers(line: str) -> list[float]:
    return [float(value) for value in FLOAT_PATTERN.findall(line)]


def read_pose(path: Path) -> np.ndarray:
    values = np.loadtxt(path, dtype=np.float64)
    if values.shape != (3, 4):
        raise ValueError(f"expected a 3x4 pose in {path}, got {values.shape}")
    pose = np.eye(4, dtype=np.float64)
    pose[:3, :] = values
    return pose


def read_relative_poses(path: Path) -> list[dict[str, object]]:
    lines = [line.strip() for line in path.read_text(encoding="utf-8").splitlines()]
    pairs: list[dict[str, object]] = []
    index = 2
    while index < len(lines):
        id_fields = lines[index].split()
        if (len(id_fields) != 4 or id_fields[0] != "id1" or
                id_fields[2] != "id2"):
            raise ValueError(f"invalid pair record at line {index + 1} in {path}")
        ids = [int(id_fields[1]), int(id_fields[3])]
        model = lines[index + 1].split(maxsplit=1)[1]
        quality = parse_numbers(lines[index + 3])
        rotation_rows = [parse_numbers(lines[index + offset]) for offset in (5, 6, 7)]
        translation = parse_numbers(lines[index + 9])
        if any(len(row) != 3 for row in rotation_rows) or len(translation) != 3:
            raise ValueError(f"invalid pose record at line {index + 1} in {path}")
        pairs.append({
            "id1": ids[0],
            "id2": ids[1],
            "model": model,
            "inliers": int(quality[0]),
            "triangulated": int(quality[1]),
            "parallax_deg": quality[2],
            "rotation": np.asarray(rotation_rows, dtype=np.float64),
            "translation": np.asarray(translation, dtype=np.float64),
        })
        index += 10
    return pairs


def rotation_error_deg(estimated: np.ndarray, reference: np.ndarray) -> float:
    cosine = (np.trace(estimated @ reference.T) - 1.0) * 0.5
    return float(np.degrees(np.arccos(np.clip(cosine, -1.0, 1.0))))


def direction_error_deg(estimated: np.ndarray, reference: np.ndarray) -> float:
    estimated_norm = np.linalg.norm(estimated)
    reference_norm = np.linalg.norm(reference)
    if estimated_norm < 1e-12 or reference_norm < 1e-12:
        return float("nan")
    cosine = float(np.dot(estimated, reference) / (estimated_norm * reference_norm))
    return float(np.degrees(np.arccos(np.clip(cosine, -1.0, 1.0))))


def parse_tagged_counts(path: Path, tag: str) -> list[int]:
    if not path.exists():
        return []
    counts = []
    prefix = f"{tag} "
    for line in path.read_text(encoding="utf-8").splitlines():
        if line.startswith(prefix):
            counts.append(int(line.split()[1]))
    return counts


def finite_summary(values: list[float]) -> dict[str, float | int | None]:
    finite = np.asarray([value for value in values if np.isfinite(value)], dtype=np.float64)
    if finite.size == 0:
        return {"count": 0, "median": None, "mean": None, "max": None}
    return {
        "count": int(finite.size),
        "median": float(np.median(finite)),
        "mean": float(np.mean(finite)),
        "max": float(np.max(finite)),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dataset", type=Path, required=True)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--json", type=Path, help="optional machine-readable report path")
    args = parser.parse_args()

    pairs = read_relative_poses(args.output_dir / "relPose.txt")
    results = []
    for pair in pairs:
        id1 = int(pair["id1"])
        id2 = int(pair["id2"])
        tcw1 = read_pose(args.dataset / f"rt_{id1}.txt")
        tcw2 = read_pose(args.dataset / f"rt_{id2}.txt")
        reference = tcw2 @ np.linalg.inv(tcw1)
        rotation_error = rotation_error_deg(pair["rotation"], reference[:3, :3])
        translation_error = direction_error_deg(pair["translation"], reference[:3, 3])
        result = {
            "id1": id1,
            "id2": id2,
            "model": pair["model"],
            "inliers": pair["inliers"],
            "triangulated": pair["triangulated"],
            "parallax_deg": pair["parallax_deg"],
            "rotation_error_deg": rotation_error,
            "translation_direction_error_deg": translation_error,
        }
        results.append(result)
        print(f"{id1:3d} -> {id2:3d}  {pair['model']:10s}  "
              f"inliers={pair['inliers']:4d}  R={rotation_error:7.3f} deg  "
              f"t={translation_error:7.3f} deg")

    feature_counts = parse_tagged_counts(args.output_dir / "features.txt", "kpSize")
    raw_match_counts = parse_tagged_counts(args.output_dir / "rawmatches.txt", "matchSize")
    report = {
        "frames": len(feature_counts),
        "features": {
            "total": int(sum(feature_counts)),
            "min_per_frame": min(feature_counts, default=0),
            "median_per_frame": float(np.median(feature_counts)) if feature_counts else 0.0,
            "max_per_frame": max(feature_counts, default=0),
        },
        "raw_pairs": len(raw_match_counts),
        "raw_matches_total": int(sum(raw_match_counts)),
        "filtered_pairs": len(results),
        "filtered_inliers_total": int(sum(int(item["inliers"]) for item in results)),
        "rotation_error_deg": finite_summary([float(item["rotation_error_deg"]) for item in results]),
        "translation_direction_error_deg": finite_summary([
            float(item["translation_direction_error_deg"]) for item in results
        ]),
        "pairs": results,
    }
    print(json.dumps({key: value for key, value in report.items() if key != "pairs"},
                     indent=2, ensure_ascii=True))
    if args.json:
        args.json.parent.mkdir(parents=True, exist_ok=True)
        args.json.write_text(json.dumps(report, indent=2, ensure_ascii=True) + "\n",
                             encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
