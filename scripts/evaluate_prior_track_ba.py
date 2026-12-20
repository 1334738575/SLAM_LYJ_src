"""Run the existing landmark-only BA and compare identical points/observations."""
import argparse
import json
import subprocess
from pathlib import Path

import numpy as np

from run_colmap_current_pipeline import read_project_poses
from triangulate_colmap_tracks_with_prior import write_ply


def read_landmarks(path):
    with path.open() as f:
        count = int(f.readline().split()[1])
        result = {}
        for _ in range(count):
            row = f.readline().split()
            pid, xyz, n = int(row[1]), np.array(row[3:6], dtype=float), int(row[7])
            obs = np.array([list(map(int, f.readline().split())) for _ in range(n)])
            result[pid] = (xyz, obs)
    return result


def stats(values):
    values = np.asarray(values)
    finite = values[np.isfinite(values)]
    if not len(finite):
        return {"count": len(values), "finite": 0}
    return {"count": len(values), "finite": len(finite),
            "median": float(np.median(finite)), "p95": float(np.percentile(finite, 95)),
            "rmse": float(np.sqrt(np.mean(finite ** 2))), "max": float(np.max(finite))}


def reprojection(landmarks, ids, poses, keypoints, params):
    errors = []
    for pid in ids:
        xyz, obs = landmarks[pid]
        pc = np.array([poses[fid][0] @ xyz + poses[fid][1] for fid, _ in obs])
        observed = np.array([keypoints[fid][kp] for fid, kp in obs])
        radius = np.linalg.norm(pc[:, :2], axis=1)
        theta = np.arctan2(radius, pc[:, 2])
        theta2 = theta ** 2
        distorted = theta * (1 + params[4]*theta2 + params[5]*theta2**2 +
                             params[6]*theta2**3 + params[7]*theta2**4)
        projected = pc[:, :2] * (distorted / np.maximum(radius, 1e-15))[:, None]
        projected = projected * params[:2] + params[2:4]
        errors.extend(np.linalg.norm(projected - observed, axis=1))
    return np.asarray(errors)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--run", type=Path, required=True)
    p.add_argument("--binary", type=Path)
    args = p.parse_args()
    run = args.run
    command = None
    if args.binary:
        command = [str(args.binary.resolve()), "--landmark-only", "--no-mesh",
                   "--camera-model", "fisheye", "--output-dir", str(run.resolve())]
        with (run / "ba.log").open("w") as log:
            subprocess.run(command, stdout=log, stderr=subprocess.STDOUT, check=True)
    before = read_landmarks(run / "triangle_landmarks_shared.txt")
    after = read_landmarks(run / "landmarks_after_ba_before_filter.txt")
    ids = list(after)
    assert set(ids) == {pid for pid, (_, obs) in before.items() if len(obs) >= 4}
    assert all(np.array_equal(before[pid][1], after[pid][1]) for pid in ids)
    prior = read_project_poses(run / "globalPoses2.txt")
    optimized = read_project_poses(run / "globalPoses_triangle_optimized.txt")
    keypoints = []
    with (run / "epipolar.txt").open() as f:
        count = int(f.readline().split()[1])
        params = np.array(f.readline().split()[3:], dtype=float)
        for fid in range(count):
            assert f.readline().strip() == f"fid {fid}"
            f.readline()
            n = int(f.readline().split()[1])
            keypoints.append(np.fromstring(f.readline(), sep=" ").reshape(n, 2))
    reference = np.load(run / "reference.npz")
    lookup = {int(pid): i for i, pid in enumerate(reference['ids'])}
    rows = [lookup[pid] for pid in ids]
    colors = reference['colors'][rows]
    xyz_ref = reference['xyz'][rows]
    xyz_before = np.asarray([before[pid][0] for pid in ids])
    xyz_after = np.asarray([after[pid][0] for pid in ids])
    assert np.isfinite(xyz_after).all()
    before_err = reprojection(before, ids, prior, keypoints, params)
    after_err = reprojection(after, ids, optimized, keypoints, params)
    centers0 = np.array([-r.T @ t for r, t in prior])
    centers1 = np.array([-r.T @ t for r, t in optimized])
    # Remove the free monocular similarity gauge only for evaluation/export.
    a, b = centers1-centers1.mean(0), centers0-centers0.mean(0)
    u, singular, vt = np.linalg.svd(b.T @ a / len(a))
    sign = np.ones(3)
    sign[-1] = np.linalg.det(u @ vt)
    rot = u @ np.diag(sign) @ vt
    scale = float(np.sum(singular*sign) / np.mean(np.sum(a*a, axis=1)))
    offset = centers0.mean(0) - scale * rot @ centers1.mean(0)
    aligned_xyz = scale * xyz_after @ rot.T + offset
    aligned_centers = scale * centers1 @ rot.T + offset
    rotation_error = [np.degrees(np.arccos(np.clip((np.trace(r1 @ r0.T)-1)/2, -1, 1)))
                      for (r0, _), (r1, _) in zip(prior, optimized)]
    write_ply(run / "points_before_ba.ply", xyz_before, colors)
    write_ply(run / "points_after_ba.ply", xyz_after, colors)
    write_ply(run / "points_after_ba_aligned.ply", aligned_xyz, colors)
    write_ply(run / "colmap_same_points.ply", xyz_ref, colors)
    filtered_xyz = np.loadtxt(run / "pointsAfterOptimize.txt").reshape(-1, 3)
    write_ply(run / "points_after_filter.ply", filtered_xyz,
              np.tile([180, 210, 255], (len(filtered_xyz), 1)))
    summary = {"command": command, "frames": len(prior), "triangulated_points": len(before),
               "optimized_points_min_4_observations": len(ids),
               "points_after_current_2px_filter": len(filtered_xyz),
               "before_reprojection_px_same_observations": stats(before_err),
               "after_reprojection_px_same_observations": stats(after_err),
               "before_distance_to_same_colmap_point": stats(np.linalg.norm(xyz_before-xyz_ref, axis=1)),
               "after_distance_to_same_colmap_point": stats(np.linalg.norm(xyz_after-xyz_ref, axis=1)),
               "after_aligned_distance_to_same_colmap_point": stats(np.linalg.norm(aligned_xyz-xyz_ref, axis=1)),
               "camera_center_displacement": stats(np.linalg.norm(centers1-centers0, axis=1)),
               "camera_center_displacement_aligned": stats(np.linalg.norm(aligned_centers-centers0, axis=1)),
               "rotation_change_deg": stats(rotation_error), "alignment_scale": scale,
               "fixed_first_pose_max_abs_change": float(max(np.max(np.abs(prior[0][0]-optimized[0][0])),
                                                           np.max(np.abs(prior[0][1]-optimized[0][1])))),
               "fixed_intrinsics": True,
               "notes": "COLMAP tracks; prior poses; widest-baseline triangulation initial points; current C++ joint BA, 10 iterations; no additional pose prior; comparison before post-BA filtering."}
    (run / "ba_summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    print(json.dumps(summary, indent=2), flush=True)


if __name__ == '__main__':
    main()
