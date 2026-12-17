#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../evaluation/data"
url="https://webshare.cvg.cit.tum.de/g/rgbd/dataset/freiburg1/rgbd_dataset_freiburg1_desk.tgz"
target=43001425
rm -f parts/part_6
curl -L --fail --retry 10 --retry-all-errors --max-time 1800 -r 258008552-301009976 -o parts/part_6 "$url"
test "$(stat -c %s parts/part_6)" -eq "$target"
cat parts/part_* > rgbd_dataset_freiburg1_desk.tgz
test "$(stat -c %s rgbd_dataset_freiburg1_desk.tgz)" -eq 344011403
stat -c '%n %s bytes' rgbd_dataset_freiburg1_desk.tgz
