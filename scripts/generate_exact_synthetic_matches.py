from pathlib import Path
import shutil
import sys
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from triangulate_groundtruth import read_pose, project_fisheye
from fisheye_geometry import project_points, unproject_pixels, theta_limit

root = Path(sys.argv[1]).resolve()
out = Path(sys.argv[2]).resolve()
samples_per_face = int(sys.argv[3]) if len(sys.argv) > 3 else 700
out.mkdir(parents=True, exist_ok=True)
(out / 'images').mkdir(exist_ok=True)
(out / 'Tcws').mkdir(exist_ok=True)

params = np.asarray([96.96632288052999, 97.19866069384328, 180.0, 180.0,
                     0.041254381773141682, -0.0098295274551544,
                     0.008283682518487505, -0.002523806216465584])
half = np.asarray([1.8, 1.2, 1.0])
rng = np.random.default_rng(123)
points = []
for axis, value in ((0, -half[0]), (0, half[0]), (1, -half[1]), (1, half[1]),
                    (2, -half[2]), (2, half[2])):
    for _ in range(samples_per_face):
        p = rng.uniform(-half, half)
        p[axis] = value
        points.append(p)
points = np.asarray(points)

all_features = []
visible_ids = []
for i in range(200):
    pose = read_pose(root / 'Tcws' / f'tcw_{i}.txt')
    rows = []
    ids = []
    camera_points = points @ pose[:3, :3].T + pose[:3, 3]
    pixels = project_points(camera_points, params)
    rays = unproject_pixels(pixels, params)
    directions = camera_points / np.linalg.norm(camera_points, axis=1)[:, None]
    reversible = np.linalg.norm(rays - directions, axis=1) < 1e-9
    for pid, uv in enumerate(pixels):
        if reversible[pid] and np.all(uv >= 2.0) and np.all(uv <= 358.0):
            rows.append(uv)
            ids.append(pid)
    all_features.append(np.asarray(rows))
    visible_ids.append(ids)

lines = ['FeatureTextVersion 3', 'FrameSize 200']
for i, rows in enumerate(all_features):
    lines += [f'fid {i}', 'camera fisheye 360 360 8 ' + ' '.join(f'{v:.17g}' for v in params),
              f'kpSize {len(rows)}', ' '.join(f'{u:.17g} {v:.17g}' for u, v in rows)]
(out / 'features.txt').write_text('\n'.join(lines) + '\n', encoding='ascii')
np.save(out / 'groundtruth_points.npy', points)
np.savez(out / 'groundtruth_feature_ids.npz', **{str(i): np.asarray(ids) for i, ids in enumerate(visible_ids)})
print('valid theta limit degrees', np.degrees(theta_limit(params)))

pairs = []
for a in range(200):
  for delta in (1, 2, 3):
    b = a + delta
    if b >= 200:
        continue
    lookup = {pid: j for j, pid in enumerate(visible_ids[b])}
    matches = [(j, lookup[pid]) for j, pid in enumerate(visible_ids[a]) if pid in lookup]
    if len(matches) >= 20:
        pairs.append((a, b, matches))
lines = ['RawMatchTextVersion 2', f'PairSize {len(pairs)}']
for a, b, matches in pairs:
    lines += [f'id1 {a} id2 {b}', f'matchSize {len(matches)}']
    lines += [f'{x} {y}' for x, y in matches]
(out / 'rawmatches.txt').write_text('\n'.join(lines) + '\n', encoding='ascii')

(out / 'cam_0.txt').write_text('model = fisheye\nparams = ' + ' '.join(f'{v:.17g}' for v in params * np.array([2,2,2,2,1,1,1,1])) + '\n', encoding='ascii')
for i in range(200):
    pose = read_pose(root / 'Tcws' / f'tcw_{i}.txt')
    np.savetxt(out / f'rt_{i}.txt', pose[:3], fmt='%.17g')
    np.savetxt(out / 'Tcws' / f'rt_{i}.txt', pose[:3], fmt='%.17g')
    shutil.copyfile(root / 'main_cam0' / f'{i}.jpg', out / 'images' / f'{i}.jpg')
print('points', len(points), 'features median', int(np.median([len(x) for x in all_features])),
      'pairs', len(pairs), 'matches', sum(len(x[2]) for x in pairs))
