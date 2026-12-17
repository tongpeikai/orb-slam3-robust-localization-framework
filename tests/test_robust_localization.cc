#include "RobustLocalization.h"
#include <cassert>
#include <cmath>
#include <opencv2/imgproc.hpp>
#include <fstream>

using namespace ORB_SLAM3;
int main() {
    cv::Mat normal(120,160,CV_8U,cv::Scalar(128));
    cv::rectangle(normal,cv::Rect(20,20,80,60),cv::Scalar(240),-1);
    ImageQualityGuard qg; ImageQuality q=qg.evaluate(normal); assert(q.contrast>0);
    ImageQuality q2; cv::Mat enhanced=qg.enhanceIfNeeded(normal,q2); assert(!enhanced.empty());
    TimestampGuard tg; cv::Mat d(normal.size(),CV_32F,cv::Scalar(1));
    assert(tg.check(normal,d,1.0).accepted); assert(!tg.check(normal,d,1.0).accepted);
    assert(tg.check(normal,d,0.5).timeReversed); assert(!tg.check(normal,cv::Mat(2,2,CV_32F),2.0).accepted);
    ImageQuality dark=qg.evaluate(cv::Mat(120,160,CV_8U,cv::Scalar(2))); assert(dark.brightness<10);
    FeatureBudgetController bc(1000,500,1500); int b=bc.update(q,10,40,4); assert(b>=500&&b<=1500);
    int stable=b; for(int i=0;i<20;++i) stable=bc.update(q,200,1,2); assert(stable<=1000);
    RuntimeTelemetry rt(3); rt.add("track",1);rt.add("track",2);rt.add("track",3);rt.add("track",4); assert(rt.stats("track").count==3);
    assert(rt.stats("track").p95>=3 && rt.stats("track").max>=4);
    KeyframeBackpressure bp; assert(bp.allow(10,false,false)==false); assert(bp.allow(10,true,false));
    assert(bp.allow(3,false,false)); assert(bp.allow(7,false,false)==false);
    return 0;
}
