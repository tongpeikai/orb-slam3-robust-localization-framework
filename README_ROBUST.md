# ORB-SLAM3 Robust Localization Framework

This working tree adds an opt-in, RGB-D-focused robustness layer to the existing ORB-SLAM3 source. It does not replace the upstream estimator and does not claim deterministic multi-threaded SLAM results.

## Current implementation

- `include/RobustLocalization.h`, `src/RobustLocalization.cc`: quality metrics/conditional CLAHE, RGB-D and timestamp guard, EWMA feature budget, bounded telemetry, bounded event diagnostics, and hysteretic keyframe backpressure.
- `include/ORBextractor.h`, `src/ORBextractor.cc`: reusable extractor with a per-frame feature cap; no extractor recreation and no pyramid-table rebuild.
- `src/Tracking.cc`: opt-in RGB-D input path and actual local-mapping queue feedback.
- `tests/test_robust_localization.cc`: deterministic module-level checks.

Enable the layer with `ORBSLAM3_ROBUST=1`. Set `ORBSLAM3_DIAGNOSTICS_DIR` to an existing directory to emit bounded `runtime.csv` and `events.csv` at tracker shutdown. The default path remains upstream-compatible.

Individual switches are available for controlled ablations. Set `ORBSLAM3_ROBUST_DISABLE` to a comma-separated list containing `quality`, `budget`, `integrity`, `backpressure`, or `diagnostics`; omitted components remain enabled. For example, `ORBSLAM3_ROBUST=1 ORBSLAM3_ROBUST_DISABLE=quality,budget` keeps timestamp protection, backpressure and diagnostics while disabling image enhancement and adaptive ORB budgeting.

The full RGB-D benchmark, trajectory metrics, and CI publication gate are intentionally not marked complete until the required toolchain and a real TUM RGB-D sequence have been run. No experimental numbers are fabricated.
