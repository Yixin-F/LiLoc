#!/usr/bin/env python3
"""Score LiLoc runs against the NCLT ground truth.

  evaluate.py init  <prior_dir> <prior_gt.csv> <new.bag> <new_gt.csv>
      prints "x y yaw" of the first scan of the new session in the frame of the prior map (0.1 m, 1 deg)
  evaluate.py score <run_dir> <gt.csv> [--prior DIR --prior-gt CSV]
      writes <run_dir>/score.json
  evaluate.py verdict <max_ate> <min_fraction> <run_dir> [<run_dir> ...] [--strict]
      prints every criterion; exit code 0 if the working parts are ok (scans processed, ATE of the first
      240 s), with --strict only if the ATE of the complete session is ok too

xyz is the RMSE of the position error after an SE(3) alignment (as evo_ape -a); xyz_rpy is the RMSE of
||E - I|| of the 4x4 error matrix (as evo_ape -a -r full). NCLT's body frame has z down and LiLoc's input
has z up; xyz_rpy is given with this constant 180 deg rotation left in ("raw") and removed ("same axes").
"""
import argparse
import json
import os
import sys

import numpy as np

FLIP = np.diag([1.0, -1.0, -1.0])
FIRST = 240.0  # s, the part of the new session that the short demo plays
SESSION = 1000.0  # s, nclt_130110 has 1022 s: shorter runs are not the complete session


def rpy_matrix(rpy):
    r, p, h = np.asarray(rpy, float).T
    cr, sr, cp, sp, ch, sh = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(h), np.sin(h)
    return np.stack([np.stack([ch * cp, ch * sp * sr - sh * cr, ch * sp * cr + sh * sr], -1),
                     np.stack([sh * cp, sh * sp * sr + ch * cr, sh * sp * cr - ch * sr], -1),
                     np.stack([-sp, cp * sr, cp * cr], -1)], -2)


def quat_matrix(q):
    x, y, z, w = (q / np.linalg.norm(q, axis=1, keepdims=True)).T
    return np.stack([np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], -1),
                     np.stack([2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)], -1),
                     np.stack([2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)], -1)], -2)


def load_gt(path):
    gt = np.genfromtxt(path, delimiter=',')
    gt = gt[np.isfinite(gt).all(axis=1)]
    gt[:, 0] *= 1e-6
    gt[:, 4:7] = np.unwrap(gt[:, 4:7], axis=0)
    return gt


def gt_at(gt, stamps):
    """Ground-truth positions and rotations (body frame, z down), interpolated at the stamps."""
    cols = np.column_stack([np.interp(stamps, gt[:, 0], gt[:, k]) for k in range(1, 7)])
    return cols[:, :3], rpy_matrix(cols[:, 3:])


def align(src, dst):
    ms, md = src.mean(0), dst.mean(0)
    u, _, vt = np.linalg.svd((dst - md).T @ (src - ms))
    s = np.diag([1.0, 1.0, np.sign(np.linalg.det(u @ vt))])
    rot = u @ s @ vt
    return rot, md - rot @ ms


def rmse(err):
    return float(np.sqrt(np.mean(np.square(err))))


def load_run(run_dir, gt):
    est = np.loadtxt(os.path.join(run_dir, 'odom_tum.txt'), ndmin=2)
    est = est[(est[:, 0] >= gt[0, 0]) & (est[:, 0] <= gt[-1, 0])]
    p_gt, r_gt = gt_at(gt, est[:, 0])
    return est, quat_matrix(est[:, 4:8]), p_gt, r_gt


def full_error(r_est, r_gt, err):
    # ||E - I||_F of the 4x4 error: the rotation part does not depend on the order of the factors
    rot = np.einsum('nji,njk->nik', r_gt, r_est) - np.eye(3)
    return rmse(np.sqrt((rot ** 2).sum((1, 2)) + err ** 2))


def score(args):
    gt = load_gt(args.gt)
    est, r_est, p_gt, r_gt = load_run(args.run_dir, gt)
    rot, trans = align(est[:, 1:4], p_gt)
    err = np.linalg.norm(est[:, 1:4] @ rot.T + trans - p_gt, axis=1)
    res = {'poses': len(est), 'gt_path_m': float(np.linalg.norm(np.diff(p_gt, axis=0), axis=1).sum()),
           'seconds': float(est[-1, 0] - est[0, 0]), 'xyz': rmse(err), 'xyz_max': float(err.max()),
           'xyz_rpy_raw': full_error(rot @ r_est, r_gt, err),
           'xyz_rpy_same_axes': full_error(rot @ r_est, r_gt @ FLIP, err)}
    first = est[:, 0] - est[0, 0] <= FIRST
    rot1, trans1 = align(est[first, 1:4], p_gt[first])
    res['xyz_first_part'] = rmse(np.linalg.norm(est[first, 1:4] @ rot1.T + trans1 - p_gt[first], axis=1))
    for name in ('total', 'reg', 'opt'):
        path = os.path.join(args.run_dir, name + '_time.txt')
        if os.path.exists(path):
            res[name + '_ms_mean'] = float(np.loadtxt(path, ndmin=1).mean())
    if args.prior:
        p_est, _, p_prior, _ = load_run(args.prior, load_gt(args.prior_gt))
        rot0, trans0 = align(p_est[:, 1:4], p_prior)
        glob = np.linalg.norm(est[:, 1:4] @ rot0.T + trans0 - p_gt, axis=1)
        # at least two prior nodes within 5 m: LiLoc's condition for using the prior constraints
        near = np.array([(np.linalg.norm(p_est[:, 1:4] - p, axis=1) < 5.0).sum() >= 2 for p in est[:, 1:4]])
        res.update(xyz_in_prior_frame=rmse(glob), prior_nodes=len(p_est), scans_near_prior=float(near.mean()),
                   xyz_in_prior_frame_near=rmse(glob[near]) if near.any() else None)
    play = os.path.join(args.run_dir, 'play.json')
    if os.path.exists(play):
        with open(play) as handle:
            res['processed_fraction'] = json.load(handle)['processed_fraction']
    with open(os.path.join(args.run_dir, 'score.json'), 'w') as handle:
        json.dump(res, handle, indent=1)
    print('[eval] ' + os.path.basename(os.path.normpath(args.run_dir)) + ': '
          + ', '.join('%s %.3f' % kv if isinstance(kv[1], float) else '%s %s' % kv for kv in res.items()))


def init(args):
    import rosbag
    with rosbag.Bag(args.bag) as bag:
        stamp = next(bag.read_messages(topics=['/points_raw'])).message.header.stamp.to_sec()
    first = np.loadtxt(os.path.join(args.prior_dir, 'odom_tum.txt'), ndmin=2)[0]
    p0, r0 = gt_at(load_gt(args.prior_gt), first[:1])
    p1, r1 = gt_at(load_gt(args.gt), np.array([stamp]))
    r0, r1 = r0[0] @ FLIP, r1[0] @ FLIP
    rot, pos = r0.T @ r1, r0.T @ (p1[0] - p0[0])
    yaw = np.deg2rad(round(np.rad2deg(np.arctan2(rot[1, 0], rot[0, 0]))))
    print('%.1f %.1f %.4f' % (pos[0], pos[1], yaw))


def verdict(args):
    working = complete = True
    for run in args.run_dirs:
        name = os.path.basename(os.path.normpath(run))
        path = os.path.join(run, 'score.json')
        if not os.path.exists(path):
            print('[demo] %s: no score (the run failed)' % name)
            working = complete = False
            continue
        with open(path) as handle:
            res = json.load(handle)
        fraction = res.get('processed_fraction', 0)
        scans, first = fraction >= args.min_fraction, res['xyz_first_part'] <= args.max_ate
        print('[demo] %s: scans processed %.1f %% (limit %.0f %%): %s'
              % (name, 100 * fraction, 100 * args.min_fraction, 'ok' if scans else 'NOT ok'))
        print('[demo] %s: ATE xyz, first %.0f s: %.3f m (limit %.2f): %s'
              % (name, FIRST, res['xyz_first_part'], args.max_ate, 'ok' if first else 'NOT ok'))
        if res['seconds'] >= SESSION:
            whole = res['xyz'] <= args.max_ate
            print('[demo] %s: ATE xyz, complete session: %.3f m (limit %.2f; Table III 1.232): %s'
                  % (name, res['xyz'], args.max_ate, 'ok' if whole else 'NOT ok'))
        else:
            whole = False
            print('[demo] %s: ATE xyz, complete session: not run (FULL=1)' % name)
        working, complete = working and scans and first, complete and whole
    good = working and (complete or not args.strict)
    print('[demo] working parts: %s, complete session: %s; exit code %d (%s)'
          % ('ok' if working else 'NOT ok', 'ok' if complete else 'NOT ok or not run', 0 if good else 1,
             'all criteria' if args.strict else 'working parts only, STRICT=1 for all criteria'))
    sys.exit(0 if good else 1)


def main():
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(required=True, dest='command')
    cmd = sub.add_parser('init')
    for name in ('prior_dir', 'prior_gt', 'bag', 'gt'):
        cmd.add_argument(name)
    cmd.set_defaults(func=init)
    cmd = sub.add_parser('score')
    cmd.add_argument('run_dir')
    cmd.add_argument('gt')
    cmd.add_argument('--prior')
    cmd.add_argument('--prior-gt')
    cmd.set_defaults(func=score)
    cmd = sub.add_parser('verdict')
    cmd.add_argument('max_ate', type=float)
    cmd.add_argument('min_fraction', type=float)
    cmd.add_argument('run_dirs', nargs='+')
    cmd.add_argument('--strict', action='store_true')
    cmd.set_defaults(func=verdict)
    args = ap.parse_args()
    args.func(args)


if __name__ == '__main__':
    main()
