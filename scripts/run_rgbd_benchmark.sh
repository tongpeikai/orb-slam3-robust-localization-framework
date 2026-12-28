#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
DATA="${1:?usage: run_rgbd_benchmark.sh DATASET_DIR [ASSOCIATIONS]}"
ASSOC="${2:-$DATA/associations.txt}"
VOC="${ROOT}/Vocabulary/ORBvoc.txt"
CFG="${ROOT}/Examples/RGB-D/TUM1.yaml"
BIN="${ROOT}/Examples/RGB-D/rgbd_tum"
LIB="${ROOT}/lib:${ROOT}/Thirdparty/g2o/lib:${ROOT}/Thirdparty/DBoW2/lib:${ROOT}/evaluation/local-opencv/usr/lib/x86_64-linux-gnu:${ROOT}/evaluation/local-deps/usr/lib/x86_64-linux-gnu"
OUT="${ROOT}/evaluation/runs/$(date +%Y%m%d_%H%M%S)"
for mode in baseline robust no_quality no_budget no_backpressure; do mkdir -p "$OUT/$mode"; done
EXPECTED="$(awk '!/^#/ && NF>=4 {n++} END{print n+0}' "$ASSOC")"
for mode in baseline robust no_quality no_budget no_backpressure; do
  (cd "$OUT/$mode"; unset ORBSLAM3_ROBUST ORBSLAM3_DIAGNOSTICS_DIR ORBSLAM3_ROBUST_DISABLE; if [ "$mode" != baseline ]; then export ORBSLAM3_ROBUST=1 ORBSLAM3_DIAGNOSTICS_DIR="$OUT/$mode"; fi; if [ "$mode" = no_quality ]; then export ORBSLAM3_ROBUST_DISABLE=quality; elif [ "$mode" = no_budget ]; then export ORBSLAM3_ROBUST_DISABLE=budget; elif [ "$mode" = no_backpressure ]; then export ORBSLAM3_ROBUST_DISABLE=backpressure; fi; LD_LIBRARY_PATH="$LIB" "$BIN" "$VOC" "$CFG" "$DATA" "$ASSOC" >run.log 2>&1)
done
python3 "$ROOT/tools/trajectory_metrics.py" "$OUT/baseline/CameraTrajectory.txt" "$DATA/groundtruth.txt" --expected-frames "$EXPECTED"
python3 "$ROOT/tools/trajectory_metrics.py" "$OUT/robust/CameraTrajectory.txt" "$DATA/groundtruth.txt" --expected-frames "$EXPECTED"
for mode in no_quality no_budget no_backpressure; do python3 "$ROOT/tools/trajectory_metrics.py" "$OUT/$mode/CameraTrajectory.txt" "$DATA/groundtruth.txt" --expected-frames "$EXPECTED"; done
echo "Artifacts: $OUT"
