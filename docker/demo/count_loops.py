#!/usr/bin/env python
# Count loop closures stored in a saved VINS-Mono pose graph (pose_graph.txt written by pose_graph on 's').
# Columns: index time VIO_T(3) PG_T(3) VIO_Q(4) PG_Q(4) loop_index loop_info(8) keypoints_num
# Usage: count_loops.py <pose_graph.txt> <gt_seq1.csv> [<gt_seq2.csv>]
# Prints "LOOPS|keyframes=..|loops=..|intra1=..|intra2=..|cross=.." (cross = seq2 keyframe -> seq1 keyframe).
from __future__ import print_function
import sys
import numpy as np

kf = {}
loops = []
for line in open(sys.argv[1]):
    f = line.split()
    if len(f) < 17:
        continue
    kf[int(f[0])] = float(f[1])
    if int(f[16]) != -1:
        loops.append((int(f[0]), int(f[16])))


def seq_of(ts):
    for k, g in enumerate(sys.argv[2:]):
        gt = np.loadtxt(g, delimiter=',', comments='#', usecols=(0,))
        if gt[0] * 1e-9 - 1 <= ts <= gt[-1] * 1e-9 + 1:
            return k + 1
    return 0


cnt = {'intra1': 0, 'intra2': 0, 'cross': 0}
seqs = dict((i, seq_of(t)) for i, t in kf.items())
for c, o in loops:
    a, b = seqs.get(c, 0), seqs.get(o, 0)
    if a == b == 1:
        cnt['intra1'] += 1
    elif a == b == 2:
        cnt['intra2'] += 1
    elif a != b:
        cnt['cross'] += 1
n1 = sum(1 for s in seqs.values() if s == 1)
n2 = sum(1 for s in seqs.values() if s == 2)
print('LOOPS|keyframes=%d|kf1=%d|kf2=%d|loops=%d|intra1=%d|intra2=%d|cross=%d'
      % (len(kf), n1, n2, len(loops), cnt['intra1'], cnt['intra2'], cnt['cross']))
