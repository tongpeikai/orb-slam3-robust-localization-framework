#!/usr/bin/env bash
set -euo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"; prefix="$root/evaluation/local-deps"; cache="$root/evaluation/local-opencv-debs"; base="https://mirrors.tuna.tsinghua.edu.cn/ubuntu"
mkdir -p "$prefix" "$cache"
files=(
  pool/universe/e/eigen3/libeigen3-dev_3.4.0-4build0.1_all.deb
  pool/main/b/boost1.83/libboost1.83-dev_1.83.0-2.1ubuntu3.3_amd64.deb
  pool/main/b/boost1.83/libboost-serialization1.83-dev_1.83.0-2.1ubuntu3.3_amd64.deb
  pool/main/b/boost1.83/libboost-serialization1.83.0_1.83.0-2.1ubuntu3.3_amd64.deb
)
for f in "${files[@]}"; do b="$cache/$(basename "$f")"; test -s "$b" || curl -L --fail --retry 3 -o "$b" "$base/$f"; dpkg-deb -x "$b" "$prefix"; done
echo "$prefix"
