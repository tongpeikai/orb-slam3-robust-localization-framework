#!/usr/bin/env bash
set -euo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"
prefix="$root/evaluation/local-opencv"
cache="$root/evaluation/local-opencv-debs"
base="https://mirrors.tuna.tsinghua.edu.cn/ubuntu"
mkdir -p "$prefix" "$cache"
declare -a files=(
  pool/universe/o/opencv/libopencv-core-dev_4.6.0+dfsg-13.1ubuntu1_amd64.deb
  pool/universe/o/opencv/libopencv-imgproc-dev_4.6.0+dfsg-13.1ubuntu1_amd64.deb
  pool/universe/o/opencv/libopencv-features2d-dev_4.6.0+dfsg-13.1ubuntu1_amd64.deb
  pool/universe/o/opencv/libopencv-features2d406t64_4.6.0+dfsg-13.1ubuntu1_amd64.deb
  pool/universe/o/opencv/libopencv-flann-dev_4.6.0+dfsg-13.1ubuntu1_amd64.deb
  pool/universe/o/opencv/libopencv-flann406t64_4.6.0+dfsg-13.1ubuntu1_amd64.deb
  pool/universe/o/opencv/libopencv-calib3d-dev_4.6.0+dfsg-13.1ubuntu1_amd64.deb
  pool/universe/o/opencv/libopencv-calib3d406t64_4.6.0+dfsg-13.1ubuntu1_amd64.deb
  pool/universe/o/opencv/libopencv-imgcodecs-dev_4.6.0+dfsg-13.1ubuntu1_amd64.deb
  pool/universe/o/opencv/libopencv-imgcodecs406t64_4.6.0+dfsg-13.1ubuntu1_amd64.deb
  pool/universe/o/opencv/libopencv-core406t64_4.6.0+dfsg-13.1ubuntu1_amd64.deb
  pool/universe/o/opencv/libopencv-imgproc406t64_4.6.0+dfsg-13.1ubuntu1_amd64.deb
  pool/universe/o/onetbb/libtbb12_2021.11.0-2ubuntu2_amd64.deb
  pool/universe/o/onetbb/libtbbmalloc2_2021.11.0-2ubuntu2_amd64.deb
  pool/universe/o/onetbb/libtbbbind-2-5_2021.11.0-2ubuntu2_amd64.deb
  pool/universe/o/onetbb/libtbb-dev_2021.11.0-2ubuntu2_amd64.deb
)
for f in "${files[@]}"; do
  b="$cache/$(basename "$f")"
  test -s "$b" || curl -L --fail --retry 3 -o "$b" "$base/$f"
  dpkg-deb -x "$b" "$prefix"
done
echo "Local prefix: $prefix"
find "$prefix/usr/include" -maxdepth 2 -type f | head
