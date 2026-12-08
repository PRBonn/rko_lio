#!/usr/bin/env python3
"""Convert one Oxford Spires sequence (raw/lidar-clouds.zip + raw/imu.csv) into the
layout expected by the rko_lio `raw` dataloader:

    out/
      imu.csv            timestamp[ns],gyro_x..z,accel_x..z
      transforms.yaml    T_imu_to_base, T_lidar_to_base (Oxford Spires "base" frame,
                         i.e. the frame of processed/trajectory/gt-tum.txt)
      lidar/<ns>.ply     x,y,z (float32) + timestamp (float64, absolute seconds)

Extrinsics come from the Oxford Spires calibration (calibration/cam-lidar-imu.yaml,
cam0 has the IMU) and oxford_spires_dataset/configs/sensor.yaml
(T_base_lidar = t[0,0,0.124], q_xyzw[0,0,1,0]).

Usage: spires_to_raw.py <lidar-clouds.zip> <imu.csv> <cam-lidar-imu.yaml> <out_dir>
"""
import sys
import zipfile
from pathlib import Path

import numpy as np
import yaml

_PCD_TYPES = {("F", 4): "f4", ("F", 8): "f8", ("U", 1): "u1", ("U", 2): "u2", ("U", 4): "u4",
              ("I", 1): "i1", ("I", 2): "i2", ("I", 4): "i4", ("U", 8): "u8", ("I", 8): "i8"}


def quat_xyzw_to_R(q):
    x, y, z, w = q / np.linalg.norm(q)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def T_from(q_xyzw, t):
    T = np.eye(4)
    T[:3, :3] = quat_xyzw_to_R(np.asarray(q_xyzw, float))
    T[:3, 3] = t
    return T


def read_pcd(buf: bytes):
    header = {}
    pos = 0
    while True:
        end = buf.index(b"\n", pos)
        line = buf[pos:end].decode("ascii").strip()
        pos = end + 1
        if not line or line.startswith("#"):
            continue
        key, *vals = line.split()
        header[key] = vals
        if key == "DATA":
            break
    assert header["DATA"][0] == "binary", header["DATA"]
    fields = []
    for i, (name, size, typ, cnt) in enumerate(zip(header["FIELDS"], header["SIZE"], header["TYPE"], header["COUNT"])):
        dt = _PCD_TYPES[(typ, int(size))]
        fields.append((name if name != "_" else f"_pad{i}", dt, (int(cnt),)) if int(cnt) > 1 else
                      (name if name != "_" else f"_pad{i}", dt))
    n = int(header["POINTS"][0])
    arr = np.frombuffer(buf, dtype=np.dtype(fields), count=n, offset=pos)
    return arr


def write_ply(path: Path, xyz: np.ndarray, t: np.ndarray):
    n = xyz.shape[0]
    rec = np.empty(n, dtype=[("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("timestamp", "<f8")])
    rec["x"], rec["y"], rec["z"], rec["timestamp"] = xyz[:, 0], xyz[:, 1], xyz[:, 2], t
    hdr = ("ply\nformat binary_little_endian 1.0\n"
           f"element vertex {n}\n"
           "property float x\nproperty float y\nproperty float z\nproperty double timestamp\nend_header\n")
    with open(path, "wb") as f:
        f.write(hdr.encode("ascii"))
        f.write(rec.tobytes())


def main():
    zip_fp, imu_fp, calib_fp, out = map(Path, sys.argv[1:5])
    (out / "lidar").mkdir(parents=True, exist_ok=True)

    # --- extrinsics
    cal = yaml.safe_load(open(calib_fp))["cam0"]
    T_cam_imu = T_from(cal["C_q_CI"], cal["C_r_CI"])
    T_cam_lidar = np.array(cal["T_cam_lidar"], float)
    # sanity: the quaternion C_q_CL (xyzw) must match the matrix T_cam_lidar
    assert np.allclose(T_from(cal["C_q_CL"], cal["C_r_CL"]), T_cam_lidar, atol=1e-6), "quaternion order mismatch"
    T_base_lidar = T_from([0, 0, 1, 0], [0, 0, 0.124])
    T_base_imu = T_base_lidar @ np.linalg.inv(T_cam_lidar) @ T_cam_imu
    with open(out / "transforms.yaml", "w") as f:
        yaml.safe_dump({"T_imu_to_base": T_base_imu.tolist(), "T_lidar_to_base": T_base_lidar.tolist()}, f)

    # --- imu: secs,nsecs,acc_x,acc_y,acc_z,ang_vel_x,ang_vel_y,ang_vel_z
    import csv
    with open(imu_fp) as fi, open(out / "imu.csv", "w", newline="") as fo:
        r = csv.DictReader(fi)
        w = csv.writer(fo)
        w.writerow(["timestamp", "gyro_x", "gyro_y", "gyro_z", "accel_x", "accel_y", "accel_z"])
        n_imu = 0
        for row in r:
            ns = int(row["secs"]) * 1_000_000_000 + int(row["nsecs"])
            w.writerow([ns, row["ang_vel_x"], row["ang_vel_y"], row["ang_vel_z"],
                        row["acc_x"], row["acc_y"], row["acc_z"]])
            n_imu += 1

    # --- lidar
    n = 0
    with zipfile.ZipFile(zip_fp) as z:
        names = sorted(nm for nm in z.namelist() if nm.endswith(".pcd"))
        for nm in names:
            stem = Path(nm).stem  # "<secs>.<nsecs 9 digits>"
            s, frac = stem.split(".")
            ns = int(s) * 1_000_000_000 + int(frac.ljust(9, "0")[:9])
            dst = out / "lidar" / f"{ns}.ply"
            if dst.exists():
                n += 1
                continue
            arr = read_pcd(z.read(nm))
            xyz = np.column_stack([arr["x"], arr["y"], arr["z"]]).astype(np.float32)
            ok = np.isfinite(xyz).all(axis=1)
            write_ply(dst, xyz[ok], arr["timestamp"].astype(np.float64)[ok])
            n += 1
            if n % 500 == 0:
                print(f"[convert] {n}/{len(names)} scans", flush=True)
    print(f"[convert] done: {n} scans, {n_imu} imu rows -> {out}")


if __name__ == "__main__":
    main()
