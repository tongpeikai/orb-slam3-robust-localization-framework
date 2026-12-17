#ifndef ORB_SLAM3_ROBUST_LOCALIZATION_H
#define ORB_SLAM3_ROBUST_LOCALIZATION_H

#include <opencv2/core.hpp>
#include <chrono>
#include <deque>
#include <mutex>
#include <string>
#include <vector>

namespace ORB_SLAM3 {

struct ImageQuality {
    double brightness=0, contrast=0, sharpness=0, texture=0, score=0;
    bool enhanced=false;
};

struct FrameIntegrity {
    bool accepted=true, duplicate=false, timeReversed=false, badInterval=false, sizeMismatch=false;
    std::string reason;
};

class ImageQualityGuard {
public:
    ImageQuality evaluate(const cv::Mat& gray) const;
    cv::Mat enhanceIfNeeded(const cv::Mat& gray, ImageQuality& q) const;
};

class TimestampGuard {
public:
    FrameIntegrity check(const cv::Mat& color, const cv::Mat& depth, double stamp);
    void reset();
private:
    bool haveLast_=false; double last_=0;
};

class FeatureBudgetController {
public:
    FeatureBudgetController(int base=1000, int min=500, int max=2000);
    int update(const ImageQuality& q, int inliers, double extractMs, int trackingState);
    void reset();
    int budget() const { return budget_; }
private:
    int base_, min_, max_, budget_; double ewmaMs_; int stableFrames_;
};

class RuntimeTelemetry {
public:
    explicit RuntimeTelemetry(size_t capacity=512);
    void add(const std::string& name, double ms);
    struct Stats { size_t count=0; double p50=0,p95=0,p99=0,max=0,overBudget=0; };
    Stats stats(const std::string& name, double budgetMs=33.3) const;
    bool writeCsv(const std::string& path) const;
    static long currentRssKb();
    static long peakRssKb();
private:
    size_t capacity_; mutable std::mutex mutex_; std::deque<std::pair<std::string,double> > samples_;
};

class FailureDiagnostics {
public:
    void record(double stamp, const std::string& event, const std::string& reason, bool inferred);
    bool writeCsv(const std::string& path) const;
private:
    struct Event { double stamp; std::string event,reason; bool inferred; };
    mutable std::mutex mutex_; std::deque<Event> events_;
};

class KeyframeBackpressure {
public:
    KeyframeBackpressure(int low=3, int high=8):low_(low),high_(high){}
    bool allow(int queueSize, bool unstable, bool initializing);
    bool pressured() const { return pressured_; }
private:
    int low_,high_; bool pressured_=false;
};

} // namespace ORB_SLAM3
#endif
