#!/usr/bin/env python
# Evaluate M-LOAM mapping runs with different feature-selection methods.
# usage: eval_gf.py RESULTS_DIR method:ratio [method:ratio ...]
# Reads (per run dir RESULTS/<method>_<ratio>/):
#   traj/stamped_groundtruth.txt                     (written by mloam_node_rv_kitti)
#   traj/stamped_mloam_map_estimate_<m>_<r>.txt      (written by lidar_mapper_keyframe)
#   time/time_mloam_mapping_<m>_<r>.txt              (N, mean ms, std ms per timer)
#   others/mapping_gf_logdet_H_<m>_<r>.txt           (log det of selected-feature info matrix)
# Prints ATE RMSE (SE(3) Umeyama alignment), relative length error (RLE, |d_est|-|d_gt| over
# 50..300 m segments), mapping latency, and a final "[demo] RESULT: PASS|FAIL" line.
from __future__ import print_function
import os, re, sys
import numpy as np

ATE_MAX = 5.0  # [m] sanity bound for a ~390 m sequence


def load_tum(fn):
    if not os.path.isfile(fn):
        return None
    d = np.loadtxt(fn, ndmin=2)
    return d if d.size else None


def quat2rot(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def associate(est, gt, max_dt=0.02):
    idx = np.searchsorted(gt[:, 0], est[:, 0])
    pairs = []
    for i, j in enumerate(idx):
        best = None
        for k in (j - 1, j):
            if 0 <= k < len(gt) and (best is None or abs(gt[k, 0] - est[i, 0]) < abs(gt[best, 0] - est[i, 0])):
                best = k
        if best is not None and abs(gt[best, 0] - est[i, 0]) < max_dt:
            pairs.append((i, best))
    return np.array(pairs, dtype=int)


def umeyama(src, dst):
    mu_s, mu_d = src.mean(0), dst.mean(0)
    C = (dst - mu_d).T.dot(src - mu_s) / len(src)
    U, _, Vt = np.linalg.svd(C)
    S = np.eye(3)
    if np.linalg.det(U) * np.linalg.det(Vt) < 0:
        S[2, 2] = -1
    R = U.dot(S).dot(Vt)
    return R, mu_d - R.dot(mu_s)


def poses(d):
    T = np.tile(np.eye(4), (len(d), 1, 1))
    for i, r in enumerate(d):
        T[i, :3, :3] = quat2rot(r[4:8])
        T[i, :3, 3] = r[1:4]
    return T


def kitti_rte(Te, Tg, lengths=(50, 100, 150, 200, 250, 300)):
    dist = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(Tg[:, :3, 3], axis=0), axis=1))])
    errs = []
    for first in range(0, len(Tg), 2):
        for L in lengths:
            last = np.searchsorted(dist, dist[first] + L)
            if last >= len(Tg):
                continue
            dg = np.linalg.inv(Tg[first]).dot(Tg[last])
            de = np.linalg.inv(Te[first]).dot(Te[last])
            # frame-invariant: error of the travelled distance over the segment. (The full KITTI
            # metric is dominated here by a constant ~1 deg pitch offset between the GT laser frame
            # made by kittiHelper's hard-coded velo-cam transform and the estimator's frame.)
            errs.append(abs(np.linalg.norm(de[:3, 3]) - np.linalg.norm(dg[:3, 3])) / L)
    return 100.0 * np.mean(errs) if errs else float('nan'), dist[-1]


def read_time(fn):
    if not os.path.isfile(fn):
        return None
    rows = [l.strip().split(',') for l in open(fn).readlines()[1:] if l.strip()]
    return {k: (int(float(r[0])), float(r[1])) for k, r in zip(('match', 'solver', 'process'), rows)}


def read_aloam_log(fn):
    """A-LOAM prints per-frame timings of laserMapping to stdout."""
    if not os.path.isfile(fn):
        return None
    pats = {'match': 'mapping data assosiation time', 'solver': 'mapping solver time', 'process': 'whole mapping time'}
    out = {}
    lines = open(fn).read().splitlines()
    for k, p in pats.items():
        # node outputs may be interleaved on one line: take the leading number only
        v = [float(re.match(r'\s*(\d+(?:\.\d+)?)', l.split(p)[1]).group(1))
             for l in lines if p in l and re.match(r'\s*\d', l.split(p)[1])]
        out[k] = (len(v), np.mean(v) if v else float('nan'))
    return out


def read_list(fn):
    if not os.path.isfile(fn):
        return np.array([])
    v = np.array([float(l) for l in open(fn).readlines()[1:] if l.strip()])
    return v[np.isfinite(v)]


def main():
    res_dir, methods = sys.argv[1], sys.argv[2:]
    rows, ok = [], True
    last_gt = None
    for m in methods:
        if ':' not in m:  # external baseline (aloam): GT taken from the M-LOAM runs (same bag)
            meth, ratio = m, '-'
            rdir = os.path.join(res_dir, m)
            suf = m
            gt = last_gt
            est = load_tum(os.path.join(rdir, 'traj/stamped_%s_map_estimate.txt' % m))
            tm = read_aloam_log(os.path.join(rdir, 'launch.log'))
            logdet = degf = np.array([])
        else:
            meth, ratio = m.split(':')
            rdir = os.path.join(res_dir, '%s_%s' % (meth, ratio))
            suf = '%s_%f' % (meth, float(ratio))
            gt = load_tum(os.path.join(rdir, 'traj/stamped_groundtruth.txt'))
            last_gt = gt if gt is not None else last_gt
            est = load_tum(os.path.join(rdir, 'traj/stamped_mloam_map_estimate_%s.txt' % suf))
            tm = read_time(os.path.join(rdir, 'time/time_mloam_mapping_%s.txt' % suf))
            logdet = read_list(os.path.join(rdir, 'others/mapping_gf_logdet_H_%s.txt' % suf))
            degf = read_list(os.path.join(rdir, 'others/mapping_gf_deg_factor_%s.txt' % suf))
        if gt is None or est is None or len(est) < 10:
            print('[eval] %-12s missing trajectory (gt=%s est=%s)' % (suf, gt is not None, est is not None))
            ok = False
            continue
        pr = associate(est, gt)
        Te, Tg = poses(est[pr[:, 0]]), poses(gt[pr[:, 1]])
        R, t = umeyama(Te[:, :3, 3], Tg[:, :3, 3])
        A = np.eye(4); A[:3, :3] = R; A[:3, 3] = t
        Te_al = np.einsum('ij,njk->nik', A, Te)
        ate = np.sqrt(np.mean(np.sum((Te_al[:, :3, 3] - Tg[:, :3, 3]) ** 2, axis=1)))
        rte, length = kitti_rte(Te_al, Tg)
        row = dict(name='%s(%s)' % (meth, ratio), n=len(est), npair=len(pr), ate=ate, rte=rte, length=length,
                   match=tm['match'][1] if tm else float('nan'), solver=tm['solver'][1] if tm else float('nan'),
                   process=tm['process'][1] if tm else float('nan'), nproc=tm['process'][0] if tm else 0,
                   logdet=logdet.mean() if len(logdet) else float('nan'),
                   degf=degf.mean() if len(degf) else float('nan'))
        rows.append(row)
        if not np.isfinite(ate) or ate > ATE_MAX:
            ok = False
    print('')
    print('[eval] KITTI odometry seq 04 (%.0f m), M-LOAM odometry + keyframe mapping, mapping-stage feature selection (+ A-LOAM baseline)' %
          (rows[0]['length'] if rows else 0))
    print('[eval] %-15s %6s %9s %9s %10s %10s %10s %8s %8s' % (
        'method(ratio)', 'poses', 'ATE[m]', 'RLE[%]', 'match[ms]', 'solver[ms]', 'map[ms]', 'logdetH', 'degfac'))
    for r in rows:
        print('[eval] %-15s %6d %9.3f %9.3f %10.2f %10.2f %10.2f %8.2f %8.2f' % (
            r['name'], r['n'], r['ate'], r['rte'], r['match'], r['solver'], r['process'], r['logdet'], r['degf']))
    print('[eval] RLE = relative error of travelled distance over 50-300 m segments')
    print('[eval] match/solver = mean per call (per optimisation iteration); map = whole mapping step per frame')
    if rows and rows[0]['name'].startswith('wo_gf'):
        base = rows[0]
        for r in rows[1:]:
            print('[eval] %-15s vs full: ATE %+.1f%%, solver time x%.2f, mapping time x%.2f' % (
                r['name'], 100 * (r['ate'] / base['ate'] - 1), r['solver'] / base['solver'], r['process'] / base['process']))
    print('[demo] RESULT: %s' % ('PASS' if ok and len(rows) == len(methods) else 'FAIL'))


if __name__ == '__main__':
    main()
