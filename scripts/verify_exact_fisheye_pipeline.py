"""Run/evaluate exact-ID fisheye matches using the actual C++ pipeline."""
import argparse
import json
import shutil
import subprocess
from pathlib import Path
import numpy as np
from triangulate_groundtruth import read_pose, read_features, write_ply
from fisheye_geometry import unproject_pixels
from evaluate_prior_track_ba import read_landmarks, stats
from run_colmap_current_pipeline import read_project_poses
from align_reconstruction_to_prior import fit_pose_sim3


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--dataset', type=Path, required=True)
    ap.add_argument('--binary', type=Path)
    ap.add_argument('--geometry-only', action='store_true')
    ap.add_argument('--prior', action='store_true', help='Triangulation + joint BA initialized with true poses')
    args = ap.parse_args()
    root = args.dataset.resolve()
    run = root / ('prior_pose_ba' if args.prior else 'run')
    run.mkdir(exist_ok=True)
    _, params, features = read_features(root / 'features.txt')
    truth = np.load(root / 'groundtruth_points.npy')
    ids = np.load(root / 'groundtruth_feature_ids.npz')
    prior = [read_pose(root / f'rt_{i}.txt') for i in range(len(features))]
    if args.binary:
        if args.prior:
            shutil.copyfile(root / 'run/epipolar.txt', run / 'epipolar.txt')
            lines = [f'FrameSize {len(prior)}']
            for i, pose in enumerate(prior):
                lines += [f'id {i} R', *[' '.join(f'{v:.17g}' for v in row) for row in pose[:3,:3]],
                          't', ' '.join(f'{v:.17g}' for v in pose[:3,3])]
            (run / 'globalPoses2.txt').write_text('\n'.join(lines)+'\n')
            switches = ['--landmark-only']
        else:
            for name in ('features.txt', 'rawmatches.txt'):
                shutil.copyfile(root / name, run / name)
            switches = ['--lightglue-results']
        command = [str(args.binary.resolve()), *switches, '--dataset', str(root),
                   '--output-dir', str(run), '--no-mesh', '--camera-model', 'fisheye']
        with (run / 'pipeline.log').open('w') as log:
            subprocess.run(command, stdout=log, stderr=subprocess.STDOUT, check=True)

    # Independent double-precision multiview triangulation, joined by true ID.
    a = np.zeros((len(truth),3,3)); b = np.zeros((len(truth),3)); counts = np.zeros(len(truth),int)
    for i,(pose,uv) in enumerate(zip(prior,features)):
        rays = unproject_pixels(uv,params) @ pose[:3,:3]
        assert np.isfinite(rays).all()
        blocks = np.eye(3)-rays[:,:,None]*rays[:,None,:]
        center = -pose[:3,:3].T @ pose[:3,3]
        indices = ids[str(i)]
        a[indices] += blocks; b[indices] += blocks @ center; counts[indices] += 1
    valid = counts >= 2
    points = np.linalg.solve(a[valid],b[valid,:,None])[...,0]
    write_ply(run / 'truth_pose_triangulated.ply',points)
    write_ply(root / 'groundtruth_exact_points.ply',truth)
    summary = {'frames':len(features), 'groundtruth_point_count':len(truth),
               'double_precision_prior_triangulation':stats(np.linalg.norm(points-truth[valid],axis=1))}
    if args.geometry_only:
        print(json.dumps(summary,indent=2),flush=True)
        assert np.max(np.linalg.norm(points-truth[valid],axis=1)) < 1e-6
        return

    optimized = read_project_poses(run / 'globalPoses_triangle_optimized.txt')
    assert len(optimized)==len(prior)
    centers = np.array([-r.T@t for r,t in optimized])
    centers_gt = np.array([-p[:3,:3].T@p[:3,3] for p in prior])
    scale, rotation, translation = fit_pose_sim3(centers,centers_gt,
        np.array([r for r,t in optimized]),np.array([p[:3,:3] for p in prior]))
    landmarks = read_landmarks(run / 'landmarks_after_ba_before_filter.txt')
    reconstructed=[]; references=[]
    for xyz,obs in landmarks.values():
        refs = [int(ids[str(int(fid))][int(kp)]) for fid,kp in obs]
        assert len(set(refs))==1, 'track joins different ground-truth IDs'
        reconstructed.append(xyz); references.append(truth[refs[0]])
    aligned = scale*np.asarray(reconstructed)@rotation.T+translation
    errors = np.linalg.norm(aligned-np.asarray(references),axis=1)
    half = np.array([1.8,1.2,1.0])
    outside = np.maximum(np.abs(aligned)-half,0)
    surface = np.linalg.norm(outside,axis=1)
    inside = np.all(np.abs(aligned)<=half,axis=1)
    surface[inside] = np.min(half-np.abs(aligned[inside]),axis=1)
    rotation_errors = [np.degrees(np.arccos(np.clip((np.trace(r@rotation.T@p[:3,:3].T)-1)/2,-1,1)))
                       for (r,t),p in zip(optimized,prior)]
    summary.update({'optimized_landmarks_before_filter':len(aligned),
        'same_id_3d_error_after_sim3':stats(errors), 'box_surface_distance':stats(surface),
        'camera_center_error_after_sim3':stats(np.linalg.norm(scale*centers@rotation.T+translation-centers_gt,axis=1)),
        'rotation_error_degrees':stats(rotation_errors), 'alignment_scale':scale,
        'intrinsics_fixed':True, 'poses_fixed':'first pose only; other poses and points optimized',
        'mode':'prior_pose_joint_BA' if args.prior else 'relative_pose_epipolar_triangulation_joint_BA'})
    write_ply(run / 'points_after_ba_aligned.ply',aligned)
    (run / 'geometry_summary.json').write_text(json.dumps(summary,indent=2)+'\n')
    print(json.dumps(summary,indent=2),flush=True)


if __name__=='__main__':
    main()
