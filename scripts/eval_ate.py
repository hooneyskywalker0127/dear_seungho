#!/usr/bin/env python3
"""Trajectory accuracy of an estimated odometry topic against ground truth.

Reads nav_msgs/Odometry from rosbag2 bags (both topics may live in the same bag),
associates by header stamp (GT linearly interpolated to the estimate's stamps) and prints
  - ATE RMSE after SE(3) Umeyama alignment (no scale)
  - ATE RMSE and final-position drift after aligning only the first pose
    (est frame origin = robot's initial pose, so T_align = T_gt(t0) * T_est(t0)^-1)

Usage (source /opt/ros/jazzy/setup.bash first):
  eval_ate.py --est-bag BAG [--est-topic /Odometry] --gt-bag BAG [--gt-topic /gt/odom]
              [--csv out.csv] [--tum PREFIX]
"""
import argparse

import numpy as np
import rosbag2_py
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message


def read_odom(bag, topic):
    """-> t (N,), p (N,3), q (N,4 xyzw), sorted by header stamp."""
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag, storage_id=""),
                rosbag2_py.ConverterOptions("", ""))
    reader.set_filter(rosbag2_py.StorageFilter(topics=[topic]))
    rows = []
    while reader.has_next():
        _, raw, _ = reader.read_next()
        m = deserialize_message(raw, Odometry)
        p, q = m.pose.pose.position, m.pose.pose.orientation
        rows.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9,
                     p.x, p.y, p.z, q.x, q.y, q.z, q.w))
    if not rows:
        raise SystemExit(f"no messages on {topic} in {bag}")
    a = np.array(sorted(rows))
    return a[:, 0], a[:, 1:4], a[:, 4:8]


def quat_to_rot(q):
    x, y, z, w = q / np.linalg.norm(q)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def umeyama(src, dst):
    """Rigid (R, t) minimising |R src + t - dst|."""
    mu_s, mu_d = src.mean(0), dst.mean(0)
    U, _, Vt = np.linalg.svd((dst - mu_d).T @ (src - mu_s))
    S = np.diag([1, 1, np.sign(np.linalg.det(U @ Vt))])
    R = U @ S @ Vt
    return R, mu_d - R @ mu_s


def stats(err):
    return (f"rmse {np.sqrt((err ** 2).mean()):.3f}  mean {err.mean():.3f}  "
            f"median {np.median(err):.3f}  max {err.max():.3f}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument("--est-bag", required=True)
    ap.add_argument("--est-topic", default="/Odometry")
    ap.add_argument("--gt-bag", required=True)
    ap.add_argument("--gt-topic", default="/gt/odom")
    ap.add_argument("--csv", help="write t, est(aligned, Umeyama) xyz, gt xyz")
    ap.add_argument("--tum", metavar="PREFIX",
                    help="write PREFIX_est.txt / PREFIX_gt.txt in TUM format (e.g. for evo_ape)")
    args = ap.parse_args()

    te, pe, qe = read_odom(args.est_bag, args.est_topic)
    tg, pg, qg = read_odom(args.gt_bag, args.gt_topic)

    if args.tum:
        np.savetxt(args.tum + "_est.txt", np.column_stack([te, pe, qe]), fmt="%.9f")
        np.savetxt(args.tum + "_gt.txt", np.column_stack([tg, pg, qg]), fmt="%.9f")

    keep = (te >= tg[0]) & (te <= tg[-1])
    te, pe, qe = te[keep], pe[keep], qe[keep]
    gt = np.stack([np.interp(te, tg, pg[:, i]) for i in range(3)], axis=1)

    path_len = np.linalg.norm(np.diff(gt, axis=0), axis=1).sum()
    print(f"est poses: {len(te)}  t = {te[0]:.2f} .. {te[-1]:.2f} s "
          f"(gt {tg[0]:.2f} .. {tg[-1]:.2f} s)  gt path length {path_len:.2f} m")

    # 1) SE(3) Umeyama alignment
    R, t = umeyama(pe, gt)
    pu = pe @ R.T + t
    eu = np.linalg.norm(pu - gt, axis=1)
    print(f"ATE (SE3 Umeyama) [m]:        {stats(eu)}")
    print(f"  final-position error [m]:   {eu[-1]:.3f}")

    # 2) first-pose alignment: world_T_est = T_gt(t0) * T_est(t0)^-1
    Rg0 = quat_to_rot(qg[np.argmin(np.abs(tg - te[0]))])
    Ra = Rg0 @ quat_to_rot(qe[0]).T
    pf = (pe - pe[0]) @ Ra.T + gt[0]
    ef = pf - gt
    en = np.linalg.norm(ef, axis=1)
    print(f"ATE (first-pose aligned) [m]: {stats(en)}")
    print(f"  final-position drift [m]:   {en[-1]:.3f}  "
          f"(dx {ef[-1, 0]:+.3f} dy {ef[-1, 1]:+.3f} dz {ef[-1, 2]:+.3f}; "
          f"{100 * en[-1] / max(path_len, 1e-9):.2f} % of path)")

    if args.csv:
        np.savetxt(args.csv, np.column_stack([te, pu, gt]), delimiter=",",
                   header="t,est_x,est_y,est_z,gt_x,gt_y,gt_z", comments="")


if __name__ == "__main__":
    main()
