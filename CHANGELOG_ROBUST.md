# Robust Localization Framework change log

## v1.0.1

- Fixed Release-safe C++ test checks and keyframe backpressure hysteresis expectations.
- Made RGB-D integrity guarding independent from quality and feature-budget switches.
- Added timestamp reset/warning handling, high-precision diagnostic timestamps, bounded-buffer counts, and post-thread-shutdown export.
- Added evidence-based loss/recovery diagnostics with loss duration and recovery frame count.
- Corrected trajectory coverage semantics and added duplicate/empty/expected-frame boundary checks.
- Rebased the report on one v1.0.1 baseline/robust validation round, retaining the measured ATE/RPE trade-off.
- Retained the upstream GPLv3 license and attribution.

## Unreleased

- Added opt-in RGB-D robustness modules with bounded diagnostics.
- Added reusable runtime ORB feature budget without recreating the extractor.
- Added lightweight module smoke test and WSL build script.
- Real-sequence RGB-D benchmark artifacts are retained under `evaluation/runs/v101_*`.
