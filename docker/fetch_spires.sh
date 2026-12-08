#!/usr/bin/env bash
# Download the Oxford Spires files needed for the RKO-LIO demo (public Hugging Face
# dataset ori-drs/oxford_spires_dataset, CC BY-NC-SA 4.0, no account needed).
# Usage: fetch_spires.sh <out_dir> [sequence]   (default 2024-03-13-observatory-quarter-02, ~2.1 GB)
set -euo pipefail
OUT=${1:?usage: fetch_spires.sh <out_dir> [sequence]}
SEQ=${2:-2024-03-13-observatory-quarter-02}
B=https://huggingface.co/datasets/ori-drs/oxford_spires_dataset/resolve/main
mkdir -p "$OUT"
get() { curl -fL --retry 5 -C - -o "$OUT/$2" "$B/$1"; }
get "sequences/$SEQ/raw/imu.csv" imu.csv
get "sequences/$SEQ/processed/trajectory/gt-tum.txt" gt-tum.txt
get "calibration/cam-lidar-imu.yaml" cam-lidar-imu.yaml
get "sequences/$SEQ/raw/lidar-clouds.zip" lidar-clouds.zip
echo "fetched $SEQ into $OUT"
