#!/usr/bin/env python3
import argparse
import math
import random
from pathlib import Path


def normalize(v):
    n = math.sqrt(sum(x * x for x in v))
    if n < 1e-12:
        return [0.0, 0.0, 0.0]
    return [x / n for x in v]


def cross(a, b):
    return [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]


def dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def mat_vec(R, p):
    return [
        R[0][0] * p[0] + R[0][1] * p[1] + R[0][2] * p[2],
        R[1][0] * p[0] + R[1][1] * p[1] + R[1][2] * p[2],
        R[2][0] * p[0] + R[2][1] * p[1] + R[2][2] * p[2],
    ]


def mat_t_vec(R, p):
    return [
        R[0][0] * p[0] + R[1][0] * p[1] + R[2][0] * p[2],
        R[0][1] * p[0] + R[1][1] * p[1] + R[2][1] * p[2],
        R[0][2] * p[0] + R[1][2] * p[1] + R[2][2] * p[2],
    ]


def mat_mul(A, B):
    return [[sum(A[r][k] * B[k][c] for k in range(3)) for c in range(3)] for r in range(3)]


def mat_t(A):
    return [[A[c][r] for c in range(3)] for r in range(3)]


def flatten_col_major(R):
    return [R[r][c] for c in range(3) for r in range(3)]


def look_at_world_to_camera(center, target):
    forward = normalize([target[i] - center[i] for i in range(3)])
    up_hint = [0.0, 0.0, 1.0]
    right = normalize(cross(up_hint, forward))
    if math.sqrt(dot(right, right)) < 1e-6:
        up_hint = [0.0, 1.0, 0.0]
        right = normalize(cross(up_hint, forward))
    up = cross(forward, right)
    Rcw = [right, up, forward]
    tcw = [-dot(Rcw[0], center), -dot(Rcw[1], center), -dot(Rcw[2], center)]
    return Rcw, tcw


def project(Rcw, tcw, point, fx, fy, cx, cy, width, height, noise):
    pc = mat_vec(Rcw, point)
    pc = [pc[i] + tcw[i] for i in range(3)]
    if pc[2] <= 0.1:
        return None
    u = fx * pc[0] / pc[2] + cx
    v = fy * pc[1] / pc[2] + cy
    if noise > 0.0:
        u += random.gauss(0.0, noise)
        v += random.gauss(0.0, noise)
    if u < 0.0 or u >= width or v < 0.0 or v >= height:
        return None
    return u, v


def build_poses(n):
    poses = []
    for i in range(n):
        a = 2.0 * math.pi * i / max(1, n)
        radius = 55.0 + 5.0 * math.sin(7.0 * a)
        center = [radius * math.cos(a), radius * math.sin(a), 18.0 + 5.0 * math.sin(3.0 * a)]
        target = [0.0, 0.0, 8.0 + 2.0 * math.sin(5.0 * a)]
        Rcw, tcw = look_at_world_to_camera(center, target)
        poses.append((Rcw, tcw, center))
    return poses


def build_points(n):
    points = []
    for _ in range(n):
        points.append([
            random.uniform(-35.0, 35.0),
            random.uniform(-35.0, 35.0),
            random.uniform(-5.0, 35.0),
        ])
    return points


def generate(args):
    random.seed(args.seed)
    fx = fy = args.focal
    cx = args.width * 0.5
    cy = args.height * 0.5
    poses = build_poses(args.poses)
    points = build_points(args.points)

    observations = []
    obs_by_pose_point = {}
    point_to_obs = {}
    for pose_id, (Rcw, tcw, _center) in enumerate(poses):
        used = set()
        attempts = 0
        while len(used) < args.obs_per_pose and attempts < args.obs_per_pose * 100:
            attempts += 1
            point_id = random.randrange(args.points)
            if point_id in used:
                continue
            uv = project(Rcw, tcw, points[point_id], fx, fy, cx, cy, args.width, args.height, args.noise)
            if uv is None:
                continue
            used.add(point_id)
            obs = (pose_id, point_id, uv[0], uv[1])
            observations.append(obs)
            obs_by_pose_point[(pose_id, point_id)] = (uv[0], uv[1])
            point_to_obs.setdefault(point_id, []).append((pose_id, uv[0], uv[1]))
        if len(used) < args.obs_per_pose:
            print(f"warning: pose {pose_id} generated {len(used)} observations")

    rotation_factors = []
    translation_factors = []
    for i in range(args.poses):
        j = (i + 1) % args.poses
        R1, t1, c1 = poses[i]
        R2, t2, c2 = poses[j]
        R12 = mat_mul(R1, mat_t(R2))
        baseline_world = normalize([c2[k] - c1[k] for k in range(3)])
        t12 = mat_vec(R2, [-baseline_world[0], -baseline_world[1], -baseline_world[2]])
        rotation_factors.append((i, j, R12))
        translation_factors.append((i, j, t12))

    epipolar_factors = []
    max_epi = args.epipolar_factors
    for obs_list in point_to_obs.values():
        if len(obs_list) < 2:
            continue
        obs_list.sort()
        for k in range(min(len(obs_list) - 1, args.epipolar_pairs_per_point)):
            pose1, u1, v1 = obs_list[k]
            pose2, u2, v2 = obs_list[k + 1]
            if pose1 == pose2:
                continue
            epipolar_factors.append((pose1, pose2, u1 - cx, v1 - cy, u2 - cx, v2 - cy, 1.0))
            if len(epipolar_factors) >= max_epi:
                break
        if len(epipolar_factors) >= max_epi:
            break

    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("w", encoding="utf-8") as f:
        f.write("# rotation translation epipolar synthetic dataset v1\n")
        f.write(f"CAMERA {fx:.12g} {fy:.12g} {cx:.12g} {cy:.12g} {args.width} {args.height} {1.0 / fx:.17g}\n")
        f.write(f"POSES {len(poses)}\n")
        for pose_id, (Rcw, tcw, _center) in enumerate(poses):
            vals = flatten_col_major(Rcw) + tcw
            f.write("POSE {} {}\n".format(pose_id, " ".join(f"{x:.17g}" for x in vals)))
        f.write(f"POINTS {len(points)}\n")
        for point_id, point in enumerate(points):
            f.write("POINT {} {}\n".format(point_id, " ".join(f"{x:.17g}" for x in point)))
        f.write(f"OBSERVATIONS {len(observations)}\n")
        for pose_id, point_id, u, v in observations:
            f.write(f"OBS {pose_id} {point_id} {u:.17g} {v:.17g}\n")
        f.write(f"ROTATION_FACTORS {len(rotation_factors)}\n")
        for i, j, R12 in rotation_factors:
            f.write("ROT {} {} {}\n".format(i, j, " ".join(f"{x:.17g}" for x in flatten_col_major(R12))))
        f.write(f"TRANSLATION_FACTORS {len(translation_factors)}\n")
        for i, j, t12 in translation_factors:
            f.write("TRANS {} {} {}\n".format(i, j, " ".join(f"{x:.17g}" for x in t12)))
        f.write(f"EPIPOLAR_FACTORS {len(epipolar_factors)}\n")
        for pose1, pose2, u1, v1, u2, v2, weight in epipolar_factors:
            f.write(f"EPI {pose1} {pose2} {u1:.17g} {v1:.17g} {u2:.17g} {v2:.17g} {weight:.17g}\n")

    print(f"wrote {args.output}")
    print(f"poses={len(poses)} points={len(points)} observations={len(observations)} epipolar={len(epipolar_factors)}")


def main():
    parser = argparse.ArgumentParser(description="Generate txt data for R/t/epipolar optimization validation.")
    parser.add_argument("--poses", type=int, default=2000)
    parser.add_argument("--points", type=int, default=500000)
    parser.add_argument("--obs-per-pose", type=int, default=1000)
    parser.add_argument("--epipolar-factors", type=int, default=2000000)
    parser.add_argument("--epipolar-pairs-per-point", type=int, default=4)
    parser.add_argument("--focal", type=float, default=1200.0)
    parser.add_argument("--width", type=int, default=1920)
    parser.add_argument("--height", type=int, default=1080)
    parser.add_argument("--noise", type=float, default=0.0)
    parser.add_argument("--seed", type=int, default=7)
    parser.add_argument("--output", type=Path, default=Path("tmp/rotation_translation_epipolar_dataset.txt"))
    args = parser.parse_args()
    if args.poses <= 0 or args.points <= 0 or args.obs_per_pose <= 0:
        raise ValueError("poses, points and obs-per-pose must be positive")
    generate(args)


if __name__ == "__main__":
    main()
