#!/usr/bin/env python
# Evaluate VINS-Mono result CSVs (vins_result_no_loop.csv from vins_estimator, vins_result_loop.csv from
# pose_graph; rows: stamp_ns,x,y,z,qw,qx,qy,qz,...; IMU/body pose in the VINS world frame) against EuRoC
# ground truth (mav0/state_groundtruth_estimate0/data.csv, body frame, Vicon world frame).
# Rows are split by sequence using the GT time ranges. Association: nearest GT stamp within 10 ms.
#   per-sequence ATE: own rigid SE3 alignment (Horn/Umeyama, as TUM evaluate_ate.py) per sequence
#   joint ATE      : ONE SE3 alignment for all sequences together -> small only if the sequences
#                    live in one consistent map frame (map merge / map reuse)
#   transfer ATE   : SE3 fitted on sequence 1 only, applied unchanged to sequence 2
# Usage: eval_vins.py <label> <result.csv> <gt_seq1.csv> [<gt_seq2.csv> ...]
# Prints human-readable lines and machine-readable "EVAL|label|key=value|..." lines.
from __future__ import print_function
import sys
import numpy as np

label, res = sys.argv[1], sys.argv[2]
gts = sys.argv[3:]


def load_res(p):
    rows = []
    for line in open(p):
        f = [x for x in line.strip().split(',') if x != '']
        if len(f) >= 4:
            rows.append([float(x) for x in f[:4]])
    a = np.array(rows).reshape(-1, 4)
    return a[:, 0] * 1e-9, a[:, 1:4]


def align(A, B):
    ma, mb = A.mean(0), B.mean(0)
    U, D, Vt = np.linalg.svd((B - mb).T.dot(A - ma) / len(A))
    S = np.eye(3)
    if np.linalg.det(U) * np.linalg.det(Vt) < 0:
        S[2, 2] = -1
    R = U.dot(S).dot(Vt)
    return R, mb - R.dot(ma)


def rmse(A, B, R, t):
    E = B - (R.dot(A.T).T + t)
    return np.sqrt((E ** 2).sum(1).mean())


t, p = load_res(res)
pairs = []
out = ['EVAL', label]
for k, g in enumerate(gts):
    gt = np.loadtxt(g, delimiter=',', comments='#')
    gt_t, gt_p = gt[:, 0] * 1e-9, gt[:, 1:4]
    sel = (t >= gt_t[0] - 1) & (t <= gt_t[-1] + 1)
    ts, ps = t[sel], p[sel]
    if len(ts) < 10:
        print('[eval] %s seq%d: only %d poses' % (label, k + 1, len(ts)))
        out.append('n%d=%d' % (k + 1, len(ts)))
        pairs.append(None)
        continue
    idx = np.clip(np.searchsorted(gt_t, ts), 1, len(gt_t) - 1)
    idx = np.where(np.abs(gt_t[idx - 1] - ts) < np.abs(gt_t[idx] - ts), idx - 1, idx)
    ok = np.abs(gt_t[idx] - ts) < 0.01
    A, B = ps[ok], gt_p[idx[ok]]
    R, tt = align(A, B)
    e = rmse(A, B, R, tt)
    cov = (ts[-1] - ts[0]) / (gt_t[-1] - gt_t[0])
    plen = np.linalg.norm(np.diff(B, axis=0), axis=1).sum()
    print('[eval] %s seq%d: %d poses, %d matched, covers %.0f%% of GT time, GT path %.1f m, ATE RMSE %.3f m (own SE3)'
          % (label, k + 1, len(ts), ok.sum(), 100 * cov, plen, e))
    out += ['n%d=%d' % (k + 1, len(ts)), 'ate%d=%.4f' % (k + 1, e), 'cov%d=%.3f' % (k + 1, cov)]
    pairs.append((A, B, R, tt))

if len(gts) > 1 and all(x is not None for x in pairs):
    A = np.vstack([x[0] for x in pairs]); B = np.vstack([x[1] for x in pairs])
    R, tt = align(A, B)
    ej = rmse(A, B, R, tt)
    R1, t1 = pairs[0][2], pairs[0][3]
    etr = rmse(pairs[1][0], pairs[1][1], R1, t1)
    print('[eval] %s joint: ATE RMSE %.3f m with ONE SE3 for all sequences; seq2 with seq1 alignment: %.3f m'
          % (label, ej, etr))
    out += ['joint=%.4f' % ej, 'transfer=%.4f' % etr]
print('|'.join(out))
