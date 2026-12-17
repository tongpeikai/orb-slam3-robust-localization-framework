#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
DATA="${1:?usage: run_fault_matrix.sh DATASET_DIR [ASSOCIATIONS] [START] [END]}"
ASSOC="${2:-$DATA/associations.txt}"; START="${3:-100}"; END="${4:-120}"
BIN="$ROOT/Examples/RGB-D/rgbd_tum"; VOC="$ROOT/Vocabulary/ORBvoc.txt"; CFG="$ROOT/Examples/RGB-D/TUM1.yaml"
LIB="$ROOT/lib:$ROOT/Thirdparty/g2o/lib:$ROOT/Thirdparty/DBoW2/lib:$ROOT/evaluation/local-opencv/usr/lib/x86_64-linux-gnu:$ROOT/evaluation/local-deps/usr/lib"
OUT="$ROOT/evaluation/runs/fault_matrix_$(date +%Y%m%d_%H%M%S)"; mkdir -p "$OUT"
for fault in brightness blur occlusion drop duplicate timestamp; do
  mkdir -p "$OUT/$fault"
  (cd "$OUT/$fault"; export ORBSLAM3_ROBUST=1 ORBSLAM3_DIAGNOSTICS_DIR="$OUT/$fault" ORBSLAM3_FAULT="$fault" ORBSLAM3_FAULT_START="$START" ORBSLAM3_FAULT_END="$END"; LD_LIBRARY_PATH="$LIB" "$BIN" "$VOC" "$CFG" "$DATA" "$ASSOC" >run.log 2>&1)
  printf '%s\t%s\n' "$fault" "$(grep -c 'frame_rejected' "$OUT/$fault/events.csv" 2>/dev/null || true)" >> "$OUT/rejections.tsv"
done
echo "Artifacts: $OUT"
