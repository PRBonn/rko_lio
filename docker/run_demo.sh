#!/usr/bin/env bash
# RKO-LIO replication demo (headless, CPU-only).
#   run_demo.sh            -> C++ unit tests (ctest) + Python tests (pytest)
#   run_demo.sh <seq_dir>  -> additionally: Oxford Spires sequence (see fetch_spires.sh)
#                             converted to the raw layout, rko_lio run, ATE/RPE vs gt-tum.txt,
#                             KISS-ICP baseline (BASELINE=0 to skip)
# Prints "[demo] RESULT: PASS" or "[demo] RESULT: FAIL".
set -uo pipefail
SEQ=${1:-}
WORK=${WORK:-}
BASELINE=${BASELINE:-1}
status=0

echo "[demo] === C++ core unit tests (ctest) ==="
ctest --test-dir /rko_lio/build/core --output-on-failure 2>&1 | tail -n 8
[ "${PIPESTATUS[0]}" -eq 0 ] || status=1

echo "[demo] === Python tests (pytest) ==="
(cd /tmp && python -m pytest -q -p no:cacheprovider /rko_lio/tests/python > /tmp/pytest.log 2>&1; rc=$?
 grep -E "^(FAILED|ERROR)|[0-9]+ (passed|failed|skipped|error)" /tmp/pytest.log; exit $rc) || status=1

if [ -n "$SEQ" ]; then
  echo "[demo] === Oxford Spires sequence: $SEQ ==="
  RAW="$SEQ/raw_rko"
  WORK=${WORK:-$SEQ/work}
  if [ ! -f "$RAW/transforms.yaml" ] || [ ! -f "$RAW/.done" ]; then
    python /rko_lio/docker/spires_to_raw.py "$SEQ/lidar-clouds.zip" "$SEQ/imu.csv" "$SEQ/cam-lidar-imu.yaml" "$RAW" \
      && touch "$RAW/.done" || { echo "[demo] conversion failed"; status=1; }
  fi
  mkdir -p "$WORK" && rm -rf "$WORK"/results/rko_lio*
  t0=$(date +%s)
  rko_lio -d raw "$RAW" --log_dir "$WORK/results" --run_name rko_lio 2>&1 | grep -v "it/s\]" | tail -n 25
  t1=$(date +%s)
  EST=$(ls "$WORK"/results/rko_lio*/rko_lio*_tum.txt 2>/dev/null | head -1)
  if [ -z "$EST" ]; then echo "[demo] no rko_lio trajectory produced"; status=1; else
    echo "[demo] rko_lio wall time: $((t1-t0)) s for $(ls "$RAW/lidar" | wc -l) scans, $(wc -l < "$EST") poses"
    python /rko_lio/docker/evaluate.py "$SEQ/gt-tum.txt" "$EST" --name RKO-LIO | tee "$WORK/eval_rko.txt" || status=1
  fi
  if [ "$BASELINE" = "1" ]; then
    echo "[demo] === Baseline: KISS-ICP (LiDAR only) on the same scans ==="
    t0=$(date +%s)
    KEST="$WORK/kiss_icp_tum.txt"
    python /rko_lio/docker/kiss_icp_baseline.py "$RAW" "$KEST" 2>&1 | tail -n 3
    t1=$(date +%s)
    [ -s "$KEST" ] || KEST=""
    if [ -n "$KEST" ]; then
      echo "[demo] KISS-ICP wall time: $((t1-t0)) s, trajectory $KEST"
      python /rko_lio/docker/evaluate.py "$SEQ/gt-tum.txt" "$KEST" --name KISS-ICP | tee "$WORK/eval_kiss.txt"
    else
      echo "[demo] KISS-ICP produced no TUM trajectory (baseline not evaluated)"
    fi
  fi
fi

if [ "$status" -eq 0 ]; then echo "[demo] RESULT: PASS"; else echo "[demo] RESULT: FAIL"; fi
exit "$status"
