#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../evaluation/data"
url="https://webshare.cvg.cit.tum.de/g/rgbd/dataset/freiburg1/rgbd_dataset_freiburg1_desk.tgz"
size=344011403
parts=8
rm -f rgbd_dataset_freiburg1_desk.tgz
rm -rf parts
mkdir parts
for i in $(seq 0 $((parts-1))); do
  start=$((size*i/parts)); end=$((size*(i+1)/parts-1))
  curl -L --fail --retry 3 --max-time 1800 -sS -r "${start}-${end}" -o "parts/part_${i}" "$url" &
done
wait
for i in $(seq 0 $((parts-1))); do test -s "parts/part_${i}"; done
cat parts/part_* > rgbd_dataset_freiburg1_desk.tgz
test "$(stat -c %s rgbd_dataset_freiburg1_desk.tgz)" -eq "$size"
stat -c '%n %s bytes' rgbd_dataset_freiburg1_desk.tgz
