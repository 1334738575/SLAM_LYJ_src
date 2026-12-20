#!/usr/bin/env python3
"""Measure how close prior triangulation points are to the synthetic box."""
from pathlib import Path
import argparse
import numpy as np

def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--points", type=Path, required=True)
    ap.add_argument("--reference", type=Path,
                    help="Use the bounds from the dataset's box_surface_points.txt")
    args = ap.parse_args()
    data = np.loadtxt(args.points, comments="#")
    if data.ndim == 1: data = data[None, :]
    p = data[:, :3]
    if args.reference:
        surface = np.loadtxt(args.reference, comments="#", ndmin=2, usecols=(0, 1, 2))
        lo = surface.min(axis=0)
        hi = surface.max(axis=0)
    else:
        lo = np.array([-0.75, -0.48, -0.30])
        hi = np.array([0.75, 0.48, 0.30])
    outside = np.maximum(np.maximum(lo - p, 0), p - hi)
    d = np.linalg.norm(outside, axis=1)
    inside = np.all((p >= lo) & (p <= hi), axis=1)
    d[inside] = np.min(np.minimum(p[inside] - lo, hi - p[inside]), axis=1)
    print(f"points {len(p)}")
    print(f"inside_box {inside.sum()} ({100*inside.mean():.2f}%)")
    for threshold in (0.01, 0.03, 0.05, 0.10, 0.20):
        n = int((d <= threshold).sum())
        print(f"within_{threshold:.2f}m {n} ({100*n/len(d):.2f}%)")
    print(f"distance_mean {d.mean():.6f}")
    print(f"distance_median {np.median(d):.6f}")
    print(f"distance_p90 {np.quantile(d, .9):.6f}")
    print(f"distance_max {d.max():.6f}")
    for axis, name in enumerate("xyz"):
        print(f"{name}_range {p[:,axis].min():.6f} {p[:,axis].max():.6f}")
    return 0

if __name__ == "__main__":
    raise SystemExit(main())
