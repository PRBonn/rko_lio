---
venue: RAL
year: 2026
repo: PRBonn__rko_lio
url: https://github.com/PRBonn/rko_lio
commit: 500d616
paper: "A Robust Approach for LiDAR-Inertial Odometry Without Sensor-Specific Modeling"
languages: C++, Python
ros: none (ROS 2 wrapper present but not built; Python package used)
upstream_docker: none
replication_files: Dockerfile, docker/run_demo.sh, docker/fetch_spires.sh, docker/spires_to_raw.py, docker/evaluate.py, docker/kiss_icp_baseline.py
base_image: python:3.12-slim-bookworm
gpu_required: "no"
data: downloaded Oxford Spires Radcliffe Observatory Quarter 01 + 02 (raw lidar-clouds.zip + imu.csv + gt-tum.txt from Hugging Face, ~2.1 GB each)
demo: ctest (C++ core) + pytest; Oxford Spires sequence converted to the rko_lio raw layout, rko_lio CLI run headless, ATE/RPE vs ground truth with evo, KISS-ICP baseline on the same scans
run_command: "docker build --progress=plain -t osrr/prbonn__rko_lio:demo . && docker/fetch_spires.sh <data>/oq02 && docker run --rm --cpus=3 --user $(id -u):$(id -g) -e HOME=/tmp -v <data>:/data osrr/prbonn__rko_lio:demo /rko_lio/docker/run_demo.sh /data/oq02"
result: success
result_detail: "ctest 51/51, pytest 42 passed; Radcliffe ATE: oq-01 0.085 m, oq-02 0.156 m, mean 0.12 m (paper 0.15 m); KISS-ICP baseline mean ATE 0.37 m (paper 0.46 m); RPE (own KITTI-style 1-100 m script) 1.6-1.7 % vs paper 0.70 % (metric implementation differs, 10-100 m segments 0.4-0.8 %)"
fixes: none needed upstream; own converter from Oxford Spires PCD zip/imu.csv/calibration to the rko_lio raw layout in the Spires base frame; chmod build dir so ctest runs as non-root; own KISS-ICP driver (generic loader has no per-point times/timestamps)
image_size: 1.0 GB
build_minutes: 7
work_minutes: 45
date: "2026-12-06"
---

## Summary

RKO-LIO is a loosely coupled LiDAR-inertial odometry. Averaged IMU readings give a motion model used for deskewing, and an adaptive orientation regularisation is added to ICP. The image builds the C++ core with its Catch2 tests and the pip package from the repository source, headless and CPU-only (no rerun viewer, no ROS 2).

All unit tests pass: 51 Catch2 tests and 42 pytest tests. I evaluated both Radcliffe sequences of Oxford Spires, one of the paper's datasets (Tab. I, "Radcliffe" = observatory-quarter-01/02), with the default configuration, as the paper does. The resulting ATE is 0.085 m and 0.156 m, a mean of 0.12 m against the paper's 0.15 m. KISS-ICP run on the same scans as a baseline gives a mean ATE of 0.37 m (paper 0.46 m), so RKO-LIO's advantage is reproduced. My RPE numbers are higher than the paper's 0.70 %. The RPE script is my own KITTI-style implementation over 1-100 m segments, and it is dominated by the 1-2 m segments; see Limitations.

## Repository

- `rko_lio/core`: the C++20 library (Eigen, Sophus, TBB, robin-map, spdlog, all fetched with FetchContent).
- `rko_lio/python`: pybind11 bindings and the `rko_lio` CLI, with the `rosbag` and `raw` dataloaders.
- `rko_lio/ros`: ROS 2 nodes.
- `tests/core` (Catch2) and `tests/python` (pytest).
- No Dockerfile upstream. Version 0.4.3 at commit 500d616.

## Steps

1. Read the README and docs. I used the paper (arXiv 2509.06593) to pick a dataset. Oxford Spires is public on Hugging Face (`ori-drs/oxford_spires_dataset`, not gated). Its ROS bags include images (5+ GB per sequence), so I used the `raw/lidar-clouds.zip` files instead: Hesai QT64 PCDs with an absolute per-point `timestamp` field, about 2 GB per sequence. I also downloaded `raw/imu.csv`, `processed/trajectory/gt-tum.txt` and `calibration/cam-lidar-imu.yaml`.
2. The GT poses are for the Spires "base" frame. The oxford_spires_dataset `configs/sensor.yaml` gives `T_base_lidar` as t = (0, 0, 0.124) with a 180° yaw. The IMU extrinsic is T_base_lidar · T_cam0_lidar⁻¹ · T_cam0_imu. `docker/spires_to_raw.py` writes the raw layout: `imu.csv` in ns, `transforms.yaml`, and `lidar/<ns>.ply` with x, y, z and the absolute timestamp. It also checks that the quaternion order matches the given matrix.
3. Dockerfile on python:3.12-slim:
   - builds the C++ core with `make core` flags (`-j3`);
   - runs `pip install .` with plyfile and rosbags (scikit-build-core, `CMAKE_BUILD_PARALLEL_LEVEL=3`);
   - installs evo and kiss-icp.
   The first build succeeded (about 4 min).
4. First run, as non-root: ctest failed with "Cannot create directory /rko_lio/build/core/Testing/Temporary". Fixed with `chmod -R a+rwX build/core` in the image.
5. rko_lio adds an index to the run directory name on repeated runs (`rko_lio_0`). The demo script now clears the old results first.
6. Baseline: the KISS-ICP generic loader gives neither per-point times nor scan timestamps. `docker/kiss_icp_baseline.py` therefore uses the KISS-ICP Python API with its default config (max range 100 m, voxel 1 m, deskew on with the per-point times, 3 threads). It writes base-frame TUM poses stamped with the scan stamps.
7. `docker/evaluate.py` computes ATE as the evo RMSE after SE(3) Umeyama alignment without scale, with association `max_diff` 0.05 s. RPE is the mean relative translational error in % over 1, 2, 5, 10, 20, 50 and 100 m segments, as stated in the paper; it also prints a per-length breakdown.
8. Rebuilt the image (about 7 min, load around 10) and ran the full demo on observatory-quarter-02 and then -01. The oq-02 result was identical to the first run.

## Result

Host load (uptime) during the runs was 8-12 on a shared host, with `--cpus=3`. rko_lio runs single-threaded, its default `max_num_threads=1`.

```
uptime before oq02:  23:30:42 load average: 7.90, 7.94, 9.34
100% tests passed, 0 tests failed out of 51
============================== 42 passed in 0.50s ==============================
[demo] rko_lio wall time: 154 s for 2755 scans, 2755 poses
[eval] RKO-LIO: ATE=0.156 m  RPE=1.72 %  (2755 poses, length 393 m)
[eval] RKO-LIO: RPE per segment length [%]: 1m 5.26, 2m 2.63, 5m 1.23, 10m 0.80, 20m 0.64, 50m 0.54, 100m 0.42
[demo] KISS-ICP wall time: 272 s, trajectory /data/oq02/work/kiss_icp_tum.txt
[eval] KISS-ICP: ATE=0.242 m  RPE=8.53 %  (2754 poses, length 392 m)
[demo] RESULT: PASS
--- oq01 (load ~12)
[demo] rko_lio wall time: 114 s for 2894 scans, 2894 poses
[eval] RKO-LIO: ATE=0.085 m  RPE=1.61 %  (2893 poses, length 397 m)
[eval] RKO-LIO: RPE per segment length [%]: 1m 4.97, 2m 2.55, 5m 1.11, 10m 0.70, 20m 0.55, 50m 0.47, 100m 0.41
[eval] KISS-ICP: ATE=0.504 m  RPE=7.51 %  (2894 poses, length 397 m)
[demo] RESULT: PASS
```

rko_lio's own profiler reported 13.7 ms per scan in Register Scan, about 73 Hz, which is faster than the 10 Hz sensor rate.

| Radcliffe (mean of oq-01, oq-02) | ATE [m] repl. | ATE [m] paper | RPE [%] repl. (own 1-100 m) | RPE [%] paper |
|---|---|---|---|---|
| RKO-LIO | 0.12 (0.085 / 0.156) | 0.15 | 1.67 | 0.70 |
| KISS-ICP | 0.37 (0.504 / 0.242) | 0.46 | 8.02 | 3.58 |

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/PRBonn__rko_lio.git
cd PRBonn__rko_lio
docker build --progress=plain -t osrr/prbonn__rko_lio:demo .
# unit tests only
docker run --rm --cpus=3 osrr/prbonn__rko_lio:demo
# Oxford Spires Radcliffe (public Hugging Face download, ~2.1 GB per sequence)
docker/fetch_spires.sh <data>/oq02                                         # observatory-quarter-02 (default)
docker/fetch_spires.sh <data>/oq01 2024-03-13-observatory-quarter-01
docker run --rm --cpus=3 --user $(id -u):$(id -g) -e HOME=/tmp -v <data>:/data \
    osrr/prbonn__rko_lio:demo /rko_lio/docker/run_demo.sh /data/oq02
# BASELINE=0 (-e BASELINE=0) skips KISS-ICP; results in <data>/oq02/work, converted scans in <data>/oq02/raw_rko (~3 GB)
```

## Limitations / notes

- **RPE.** The ATE matches the paper (it is even slightly better), but my pooled RPE is about 2.4x the paper's value. Its breakdown is 1 m segments about 5 %, 10 m about 0.75 %, 100 m about 0.4 %. The paper cites the Kinematic-ICP evaluation [8] for this metric and does not publish the script. The difference is most likely in how short segments are handled or weighted: small GT and odometry jitter on walking (backpack) data gives large percentages over 1-2 m. KISS-ICP shows the same pattern. The ordering RKO-LIO < KISS-ICP holds by a factor of about 5 on RPE, as in the paper.
- **Data path.** I ran on the raw PCD and CSV files through the repository's own `raw` dataloader, not on the ROS bags (which contain images and are 5+ GB). The extrinsics are hand-assembled from the dataset calibration (see Steps), whereas the paper used the dataset extrinsics, probably from bag TFs.
- **What was not run.** I did not run the ROS 2 nodes or the rerun viewer, and evaluated only one of the paper's five Oxford Spires scenes. FAST-LIO2 and DLIO were not run. KISS-ICP was run through its Python API with its defaults. I did not check whether the paper's KISS-ICP used per-point deskewing.
- **Run time.** All runs were CPU-only. Wall times (114-154 s for about 280 s of data) were measured on a loaded host.
