#!/usr/bin/env python3
"""ATE (evo, SE(3) Umeyama alignment, RMSE in m) and KITTI-style RPE (mean relative
translational error in %, averaged over segment lengths) as used in the RKO-LIO paper
(Sec. IV-A: 1, 2, 5, 10, 20, 50, 100 m segments for Oxford Spires / Leg-KILO / DigiForests).

Usage: evaluate.py <gt_tum> <est_tum> [--name NAME] [--t_max_diff 0.05]
Prints one line:  [eval] NAME: ATE=<m> m  RPE=<%> %  (N poses, length L m)
"""
import argparse

import numpy as np
from evo.core import sync
from evo.core.metrics import APE, PoseRelation, StatisticsType
from evo.tools import file_interface

SEGMENTS = [1, 2, 5, 10, 20, 50, 100]


def kitti_rpe(poses_gt, poses_est, lengths=SEGMENTS, step=1):
    d = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(poses_gt[:, :3, 3], axis=0), axis=1))])
    errs = []
    n = len(poses_gt)
    for first in range(0, n, step):
        for L in lengths:
            last = np.searchsorted(d, d[first] + L)
            if last >= n:
                continue
            dg = np.linalg.inv(poses_gt[first]) @ poses_gt[last]
            de = np.linalg.inv(poses_est[first]) @ poses_est[last]
            e = np.linalg.inv(de) @ dg
            errs.append((L, np.linalg.norm(e[:3, 3]) / L))
    if not errs:
        return float("nan"), d[-1], {}
    errs = np.array(errs)
    per_len = {int(L): 100.0 * errs[errs[:, 0] == L, 1].mean() for L in lengths if (errs[:, 0] == L).any()}
    return 100.0 * float(errs[:, 1].mean()), d[-1], per_len


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("gt")
    ap.add_argument("est")
    ap.add_argument("--name", default="est")
    ap.add_argument("--t_max_diff", type=float, default=0.05)
    a = ap.parse_args()
    gt = file_interface.read_tum_trajectory_file(a.gt)
    est = file_interface.read_tum_trajectory_file(a.est)
    gt, est = sync.associate_trajectories(gt, est, max_diff=a.t_max_diff)
    est.align(gt, correct_scale=False)
    ape = APE(PoseRelation.translation_part)
    ape.process_data((gt, est))
    ate = ape.get_statistic(StatisticsType.rmse)
    rpe, length, per_len = kitti_rpe(np.array(gt.poses_se3), np.array(est.poses_se3), step=5)
    print(f"[eval] {a.name}: ATE={ate:.3f} m  RPE={rpe:.2f} %  ({gt.num_poses} poses, length {length:.0f} m)")
    print(f"[eval] {a.name}: RPE per segment length [%]: " + ", ".join(f"{L}m {v:.2f}" for L, v in per_len.items()))


if __name__ == "__main__":
    main()
