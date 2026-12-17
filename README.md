# ORB-SLAM3 Robust Localization Framework

面向机器人、自动驾驶、视觉算法和 C++ 底层软件岗位的轻量化 ORB-SLAM3 二次开发项目。项目直接基于上游 ORB-SLAM3 源码，保留 GPLv3、原始算法和第三方归属，不训练模型、不依赖实体硬件，优先验证 RGB-D 路径。

## 上游来源与许可

核心系统来源于 [UZ-SLAMLab/ORB_SLAM3](https://github.com/UZ-SLAMLab/ORB_SLAM3)。上游完整说明、作者、论文引用和版权信息保留在 [README_UPSTREAM.md](README_UPSTREAM.md)；本项目继续遵循 [GPLv3](LICENSE)。新增工程代码位于 `include/RobustLocalization.h`、`src/RobustLocalization.cc` 及相关 ORB-SLAM3 调用点。

## 架构

```text
RGB-D input
    │
    ├─ FrameIntegrity / TimestampGuard ── rejected-frame diagnostics
    ├─ ImageQualityGuard ── optional CLAHE ──┐
    ├─ FeatureBudgetController ──────────────┼─ Tracking ── pose/trajectory
    │                                        │       │
    │                                        │       └─ keyframe backpressure
    │                                        └─ ORBextractor (persistent instance)
    └─ bounded RuntimeTelemetry + FailureDiagnostics
                         │
              CSV metrics / fault regression
```

## 七项独立贡献

1. 自适应 ORB 特征预算：纹理、有效匹配、状态和 EWMA 延迟驱动，含上下限与滞回。
2. 图像质量感知增强：亮度、对比度、Laplacian 方差和纹理评估，仅对适合的低对比度帧使用 CLAHE。
3. 帧完整性与时间戳保护：空帧、尺寸、有限时间戳、重复/倒退、RGB-D 尺寸和异常间隔检查。
4. 关键帧自适应背压：读取 LocalMapping 实际队列，高低水位和滞回，保留初始化及不稳定跟踪路径。
5. 跟踪失败归因：初始化失败、退化、丢失、重定位恢复和输入拒绝事件输出 CSV。
6. 有界运行时监控：固定容量并发缓冲，ORB/Tracking/LocalMapping 阶段耗时、P50/P95/P99、最大延迟和 RSS。
7. 故障注入与轨迹回归：固定区间、在线亮度/模糊/遮挡/丢帧/重复帧/时间戳故障，SE(3) 对齐、ATE/RPE/覆盖率。

全部功能默认关闭，使用 `ORBSLAM3_ROBUST=1` 启用。可用 `ORBSLAM3_ROBUST_DISABLE=quality,budget,integrity,backpressure,diagnostics` 做组件级消融。

## 真实量化结果

数据为 TUM RGB-D `freiburg1_desk` 单序列，596 个 RGB-D 关联，下载压缩包 344,011,403 bytes。相同 Release headless 配置下：

| 指标 | Baseline | Robust | 证据 |
|---|---:|---:|---|
| ATE RMSE，SE(3)，无尺度缩放 | 0.0520144 m | 0.0448845 m | `evaluation/runs/*/metrics.json` |
| RPE RMSE | 0.00927546 m | 0.00942301 m | 同一评估脚本 |
| 平均 Tracking 时间 | 0.01096 s | 0.0083129 s | `run.log` |
| 轨迹覆盖率 | 1.000 | 1.000 | `trajectory_metrics.py` |
| 峰值 RSS | — | 551,668 KiB | `runtime.csv` |

结果是单序列工程验证，不代表统计显著性或普适性能提升；完整原始结果见 [实验报告](EXPERIMENT_REPORT.md)。

## 快速构建与运行

```bash
cmake -S . -B evaluation/build-headless -DCMAKE_BUILD_TYPE=Release \
  -DORB_SLAM3_HEADLESS=ON \
  -DORB_SLAM3_LOCAL_PREFIX=$PWD/evaluation/local-opencv \
  -DORB_SLAM3_LOCAL_DEPS_PREFIX=$PWD/evaluation/local-deps
cmake --build evaluation/build-headless --target rgbd_tum -j1
scripts/run_rgbd_benchmark.sh evaluation/data/rgbd_dataset_freiburg1_desk
```

需要已有 ORBvoc 词袋和 TUM RGB-D 数据。项目不在发布包中携带数据集、编译产物或本地依赖缓存。

## 测试与复现

```bash
cmake -S . -B evaluation/build-tests -DORB_SLAM3_BUILD_TESTS=ON
cmake --build evaluation/build-tests -j1
ctest --test-dir evaluation/build-tests --output-on-failure
python3 -m py_compile tools/*.py
scripts/run_fault_matrix.sh evaluation/data/rgbd_dataset_freiburg1_desk
```

单元测试覆盖质量评估、时间戳拒绝、预算边界/滞回、背压滞回和有界分位数；[实验报告](EXPERIMENT_REPORT.md)记录真实 RGB-D baseline、Robust、故障和资源证据。

## 已知限制

本次主验收仅覆盖 RGB-D、headless、单个小型真实 TUM 序列；单目、双目、IMU、Viewer 和 ROS 未作为主验收范围。多线程 SLAM 不宣称完全确定性。CI 采用依赖精简的模块测试；完整本地构建使用 WSL2 用户本地依赖。

## 文档

- [架构说明](ARCHITECTURE_ROBUST.md)
- [实验报告](EXPERIMENT_REPORT.md)
- [变更记录](CHANGELOG_ROBUST.md)
- [上游 README](README_UPSTREAM.md)
