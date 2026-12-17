#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
BUILD="${ROOT}/build_robust"
cmake -S "$ROOT" -B "$BUILD" -DCMAKE_BUILD_TYPE=Release -DORB_SLAM3_BUILD_TESTS=ON
cmake --build "$BUILD" -j2 --target robust_localization_test
ctest --test-dir "$BUILD" --output-on-failure -R robust_localization_test
echo "Module smoke test complete. Real RGB-D trajectory metrics require a local TUM sequence and rgbd_tum build."
