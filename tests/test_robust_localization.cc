#include "RobustLocalization.h"
#include <cmath>
#include <opencv2/imgproc.hpp>
#include <fstream>
#include <iostream>

#define CHECK_TRUE(condition) do { if(!(condition)) { std::cerr << "FAIL: " << #condition << "\\n"; return 1; } } while(false)

using namespace ORB_SLAM3;
int main() {
    cv::Mat normal(120,160,CV_8U,cv::Scalar(128));
    cv::rectangle(normal,cv::Rect(20,20,80,60),cv::Scalar(240),-1);
    ImageQualityGuard qg; ImageQuality q=qg.evaluate(normal); CHECK_TRUE(q.contrast>0);
    ImageQuality q2; cv::Mat enhanced=qg.enhanceIfNeeded(normal,q2); CHECK_TRUE(!enhanced.empty());
    TimestampGuard tg; cv::Mat d(normal.size(),CV_32F,cv::Scalar(1));
    CHECK_TRUE(tg.check(normal,d,1.0).accepted); CHECK_TRUE(!tg.check(normal,d,1.0).accepted);
    CHECK_TRUE(tg.check(normal,d,0.5).timeReversed); CHECK_TRUE(!tg.check(normal,cv::Mat(2,2,CV_32F),2.0).accepted);
    tg.reset(); CHECK_TRUE(tg.check(normal,d,10.0).accepted); FrameIntegrity largeGap=tg.check(normal,d,11.5); CHECK_TRUE(largeGap.accepted && largeGap.badInterval);
    ImageQuality dark=qg.evaluate(cv::Mat(120,160,CV_8U,cv::Scalar(2))); CHECK_TRUE(dark.brightness<10);
    FeatureBudgetController bc(1000,500,1500); int b=bc.update(q,10,40,4); CHECK_TRUE(b>=500&&b<=1500);
    int stable=b; for(int i=0;i<20;++i) stable=bc.update(q,200,1,2); CHECK_TRUE(stable<=1000);
    RuntimeTelemetry rt(3); rt.add("track",1);rt.add("track",2);rt.add("track",3);rt.add("track",4); CHECK_TRUE(rt.stats("track").count==3);
    CHECK_TRUE(rt.stats("track").p95>=3 && rt.stats("track").max>=4);
    KeyframeBackpressure bp; CHECK_TRUE(!bp.allow(10,false,false)); CHECK_TRUE(!bp.allow(7,false,false));
    CHECK_TRUE(bp.allow(3,false,false)); CHECK_TRUE(bp.allow(7,false,false));
    CHECK_TRUE(bp.allow(10,true,false));
    return 0;
}
