# ORB-SLAM3 Robust Localization Framework

An engineering extension of [ORB-SLAM3](https://github.com/UZ-SLAMLab/ORB_SLAM3) for robust RGB-D localization. The upstream SLAM core, authorship, third-party code, and GPLv3 license are preserved. The upstream documentation is available in [README_UPSTREAM.md](README_UPSTREAM.md).

## Architecture

```text
RGB-D frame
    ├── FrameIntegrity / TimestampGuard ── rejected-frame events
    ├── ImageQualityGuard ── conditional CLAHE ──┐
    ├── FeatureBudgetController ─────────────────┼── Tracking ── trajectory
    │                                            └── keyframe backpressure
    ├── persistent ORBextractor
    └── bounded RuntimeTelemetry + FailureDiagnostics ── CSV/JSON evaluation
```

## Contributions

1. Adaptive ORB feature budgeting using texture, inliers, tracking state, EWMA latency, bounds, and hysteresis without recreating the extractor.
2. Image-quality assessment using brightness, contrast, Laplacian variance, and texture statistics with conditional CLAHE enhancement.
3. RGB-D frame integrity and timestamp protection for empty input, dimensions, non-finite/repeated/reversed timestamps, and abnormal intervals.
4. LocalMapping queue-aware keyframe backpressure with high/low watermarks, hysteresis, and initialization/recovery exceptions.
5. Evidence-based tracking failure and recovery diagnostics, including observed state transitions, loss duration, and recovery frame count.
6. Bounded, mutex-protected runtime telemetry with stage samples, P50/P95/P99, maximum latency, buffer capacity, and RSS.
7. Deterministic online fault injection and trajectory regression with SE(3) alignment, no scale fitting, ATE, RPE, coverage, and GT match rate.

The robustness layer is disabled by default. Enable it with `ORBSLAM3_ROBUST=1`. Component ablations use `ORBSLAM3_ROBUST_DISABLE=quality,budget,integrity,backpressure,diagnostics`.

## Quantitative validation

The primary validation uses one real TUM RGB-D `freiburg1_desk` sequence with 596 associated RGB-D frames. The downloaded archive was 344,011,403 bytes. These are engineering measurements from one run, not statistical claims.

| Metric | Baseline | Robust | Definition |
|---|---:|---:|---|
| ATE RMSE | 0.0558559 m | 0.0586449 m | first-pose SE(3) alignment, no scale |
| RPE RMSE | 0.00946068 m | 0.00942369 m | consecutive translation increments |
| Output coverage | 1.000 | 1.000 | matched output pairs / expected input frames |
| GT match rate | 0.255246 | 0.255246 | matched pairs / GT rows |
| Mean tracking time | 0.0196509 s | 0.0140126 s | v1.0.1 RGB-D run logs |
| Peak RSS | — | 546,004 KiB | v1.0.1 runtime telemetry |

The v1.0.1 RPE result is retained as measured; Robust is slightly better on RPE but worse on ATE in this run. Raw artifacts are under `evaluation/runs/v101_*`; the consolidated record is [evaluation/runs/summary.json](evaluation/runs/summary.json). `telemetry_samples_retained` is the shared bounded buffer total; stage-specific fields report per-stage samples.

## Build and run

The supported lightweight path is headless RGB-D on Ubuntu/WSL2. Install standard dependencies when available:

```bash
sudo apt-get update
sudo apt-get install -y build-essential cmake libopencv-dev libeigen3-dev libboost-serialization-dev zlib1g-dev
```

Build the included third-party components and the headless RGB-D target:

```bash
cmake -S . -B evaluation/build-headless -DCMAKE_BUILD_TYPE=Release -DORB_SLAM3_HEADLESS=ON
cmake --build evaluation/build-headless --target rgbd_tum -j2
```

Download the official ORB-SLAM3 vocabulary from the upstream release/source distribution, then extract it as `Vocabulary/ORBvoc.txt`:

```bash
tar -xzf Vocabulary/ORBvoc.txt.tar.gz -C Vocabulary
```

Run a sequence with diagnostics:

```bash
ORBSLAM3_ROBUST=1 ORBSLAM3_DIAGNOSTICS_DIR="$PWD/evaluation/runs/robust" \
  Examples/RGB-D/rgbd_tum Vocabulary/ORBvoc.txt Examples/RGB-D/TUM1.yaml \
  evaluation/data/rgbd_dataset_freiburg1_desk \
  evaluation/data/rgbd_dataset_freiburg1_desk/associations.txt
```

## Tests and reproduction

```bash
cmake -S . -B evaluation/build-tests -DORB_SLAM3_BUILD_TESTS=ON
cmake --build evaluation/build-tests -j2
ctest --test-dir evaluation/build-tests --output-on-failure
python3 -m py_compile tools/*.py
scripts/run_rgbd_benchmark.sh evaluation/data/rgbd_dataset_freiburg1_desk
scripts/run_fault_matrix.sh evaluation/data/rgbd_dataset_freiburg1_desk
```

The trajectory evaluator reports `output_coverage` over expected input frames separately from `gt_match_rate`. It rejects duplicate estimate timestamps from the matched set and reports empty/insufficient trajectories as unavailable.

## Limitations

The release acceptance scope is headless RGB-D on one small real TUM sequence. Monocular, stereo, IMU, ROS, and Viewer paths are not primary acceptance targets. Multi-threaded SLAM is not claimed to be bitwise deterministic. The reported metrics are not a complete scientific ablation study.

## License and attribution

ORB-SLAM3 and included upstream components remain under the official [GNU GPLv3 license](LICENSE). Copyright notices and original author attribution are retained in the source tree and [README_UPSTREAM.md](README_UPSTREAM.md).

