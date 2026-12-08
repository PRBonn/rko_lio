#!/usr/bin/env python3
"""KISS-ICP baseline (LiDAR only, default config: max_range 100 m, voxel 1.0 m, deskew on)
on the rko_lio raw layout produced by spires_to_raw.py. Uses the per-point timestamps for
deskewing and writes a TUM trajectory of the *base* frame (lidar pose * T_lidar_base), so it
is directly comparable with the ground truth and with RKO-LIO.

Usage: kiss_icp_baseline.py <raw_dir> <out_tum>
"""
import os
import sys
from pathlib import Path

import numpy as np
import yaml
from kiss_icp.config import KISSConfig
from kiss_icp.kiss_icp import KissICP
from plyfile import PlyData
from scipy.spatial.transform import Rotation


def main():
    raw, out = Path(sys.argv[1]), Path(sys.argv[2])
    T_base_lidar = np.array(yaml.safe_load(open(raw / "transforms.yaml"))["T_lidar_to_base"])
    T_lidar_base = np.linalg.inv(T_base_lidar)
    cfg = KISSConfig()
    cfg.mapping.voxel_size = cfg.data.max_range / 100.0
    cfg.registration.max_num_threads = int(os.environ.get("KISS_THREADS", "3"))
    odom = KissICP(cfg)
    files = sorted((raw / "lidar").glob("*.ply"))
    lines = []
    for i, f in enumerate(files):
        v = PlyData.read(str(f))["vertex"].data
        pts = np.column_stack([v["x"], v["y"], v["z"]]).astype(np.float64)
        t = v["timestamp"].astype(np.float64)
        t = (t - t.min()) / max(t.max() - t.min(), 1e-9)
        odom.register_frame(pts, t)
        T = odom.last_pose @ T_lidar_base
        q = Rotation.from_matrix(T[:3, :3]).as_quat()
        stamp = int(f.stem) * 1e-9
        lines.append(f"{stamp:.6f} {T[0,3]:.6f} {T[1,3]:.6f} {T[2,3]:.6f} {q[0]:.6f} {q[1]:.6f} {q[2]:.6f} {q[3]:.6f}\n")
        if (i + 1) % 500 == 0:
            print(f"[kiss-icp] {i+1}/{len(files)} scans", flush=True)
    out.write_text("".join(lines))
    print(f"[kiss-icp] wrote {len(lines)} poses to {out}")


if __name__ == "__main__":
    main()
