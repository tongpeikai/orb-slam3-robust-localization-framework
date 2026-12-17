# Experiment status

This file records execution evidence, not intended results.

| Check | Status | Evidence |
|---|---|---|
| Source changes present | complete | `include/RobustLocalization.h`, `src/RobustLocalization.cc`, `src/Tracking.cc`, `src/ORBextractor.cc` |
| CMake configure | complete | headless Release configure with local OpenCV/Eigen/Boost prefixes |
| C++ unit test | complete | `evaluation/build-tests`: 1/1 passed |
| RGB-D end-to-end | complete | 596-frame `freiburg1_desk` baseline and robust runs |
| Baseline/improved metrics | complete | `EXPERIMENT_REPORT.md` and preserved run artifacts |
| Remote publish | not performed | explicitly deferred |

The recorded figures are limited to the single real sequence and exact commands documented in `EXPERIMENT_REPORT.md`; no broader performance claim is made.
