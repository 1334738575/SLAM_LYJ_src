"""Export landmark subsets with stronger multi-view support."""

from __future__ import annotations

import argparse
from pathlib import Path


def write_ply(path: Path, rows: list[list[str]]) -> None:
    with path.open("w", newline="\n") as stream:
        stream.write("ply\nformat ascii 1.0\n")
        stream.write("comment Filtered by landmark observation count\n")
        stream.write(f"element vertex {len(rows)}\n")
        stream.write("property float x\nproperty float y\nproperty float z\n")
        stream.write("property uchar red\nproperty uchar green\nproperty uchar blue\n")
        stream.write("element face 0\nproperty list uchar int vertex_indices\nend_header\n")
        for fields in rows:
            stream.write(" ".join(fields[1:7]) + "\n")


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("landmarks", type=Path)
    parser.add_argument("--thresholds", type=int, nargs="+", default=[3, 4, 5])
    args = parser.parse_args()
    rows = []
    for line in args.landmarks.read_text().splitlines():
        if not line or line.startswith("#"):
            continue
        fields = line.split()
        if len(fields) >= 8:
            rows.append(fields)
    for threshold in args.thresholds:
        kept = [fields for fields in rows if int(fields[7]) >= threshold]
        output = args.landmarks.parent / f"triangulated_points_obs_ge_{threshold}.ply"
        write_ply(output, kept)
        print(f"observations>={threshold}: {len(kept)} -> {output}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
