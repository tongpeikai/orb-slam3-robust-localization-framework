#include "RobustLocalization.h"
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <sys/resource.h>
#include <unistd.h>

namespace ORB_SLAM3 {
ImageQuality ImageQualityGuard::evaluate(const cv::Mat& gray) const {
    ImageQuality q; if(gray.empty()) return q; cv::Scalar m,s; cv::meanStdDev(gray,m,s);
    q.brightness=m[0]; q.contrast=s[0]; cv::Mat lap; cv::Laplacian(gray,lap,CV_64F); cv::meanStdDev(lap,m,s); q.sharpness=s[0]*s[0];
    cv::Mat local, detail; cv::blur(gray,local,cv::Size(3,3)); cv::absdiff(gray,local,detail); q.texture=cv::mean(detail)[0];
    q.score=0.35*std::min(q.contrast/50.,1.)+0.35*std::min(q.sharpness/12.,1.)+0.30*std::min(q.texture/12.,1.);
    return q;
}
cv::Mat ImageQualityGuard::enhanceIfNeeded(const cv::Mat& gray, ImageQuality& q) const {
    if(gray.empty() || q.sharpness<3.0 || q.contrast>18.0 || q.brightness<25.0) return gray;
    cv::Mat out; cv::Ptr<cv::CLAHE> c=cv::createCLAHE(2.0,cv::Size(8,8)); c->apply(gray,out); q.enhanced=true; return out;
}
FrameIntegrity TimestampGuard::check(const cv::Mat& color,const cv::Mat& depth,double stamp) {
    FrameIntegrity r; if(color.empty()||depth.empty()){r.accepted=false;r.reason="empty";return r;}
    if(color.rows!=depth.rows||color.cols!=depth.cols){r.accepted=false;r.sizeMismatch=true;r.reason="rgbd_size_mismatch";return r;}
    if(!std::isfinite(stamp)){r.accepted=false;r.reason="nonfinite_timestamp";return r;}
    if(haveLast_){ if(stamp==last_) r.duplicate=true; if(stamp<last_) r.timeReversed=true; if(stamp-last_>1.0) r.badInterval=true; }
    if(r.duplicate||r.timeReversed){r.accepted=false;r.reason=r.duplicate?"duplicate_timestamp":"timestamp_reversed";return r;}
    if(r.badInterval) r.reason="large_interval_warning";
    last_=stamp;haveLast_=true;return r;
}
void TimestampGuard::reset(){haveLast_=false;last_=0;}
FeatureBudgetController::FeatureBudgetController(int base,int min,int max):base_(base),min_(min),max_(max),budget_(base),ewmaMs_(0),stableFrames_(0){}
int FeatureBudgetController::update(const ImageQuality&q,int inliers,double ms,int state){
    ewmaMs_=ewmaMs_==0?ms:0.85*ewmaMs_+0.15*ms; bool unstable=state!=2||inliers<40||q.score<.25;
    if(unstable){budget_=std::min(max_,budget_+std::max(20,base_/10));stableFrames_=0;} else if(++stableFrames_>=5&&q.score>.65&&ewmaMs_<25) budget_=std::max(min_,budget_-std::max(10,base_/20)); return budget_;
}
void FeatureBudgetController::reset(){budget_=base_;ewmaMs_=0;stableFrames_=0;}
RuntimeTelemetry::RuntimeTelemetry(size_t c):capacity_(c){}
void RuntimeTelemetry::add(const std::string&n,double ms){std::lock_guard<std::mutex>l(mutex_);if(samples_.size()>=capacity_)samples_.pop_front();samples_.push_back(std::make_pair(n,ms));}
RuntimeTelemetry::Stats RuntimeTelemetry::stats(const std::string&n,double b)const{std::lock_guard<std::mutex>l(mutex_);std::vector<double>v;for(auto&s:samples_)if(s.first==n)v.push_back(s.second);Stats r;r.count=v.size();if(v.empty())return r;std::sort(v.begin(),v.end());r.p50=v[v.size()/2];r.p95=v[(v.size()*95)/100];r.p99=v[(v.size()*99)/100];r.max=v.back();for(double x:v)if(x>b)r.overBudget++;r.overBudget/=v.size();return r;}
bool RuntimeTelemetry::writeCsv(const std::string&p)const{std::lock_guard<std::mutex>l(mutex_);std::ofstream f(p.c_str());if(!f)return false;f<<std::setprecision(17);f<<"stage,value\n";for(auto&s:samples_)f<<s.first<<","<<s.second<<"\n";f<<"buffer_capacity,"<<capacity_<<"\n";f<<"samples_retained,"<<samples_.size()<<"\n";f<<"rss_current_kb,"<<currentRssKb()<<"\n";f<<"rss_peak_kb,"<<peakRssKb()<<"\n";std::vector<std::string> names;for(auto&s:samples_)if(std::find(names.begin(),names.end(),s.first)==names.end())names.push_back(s.first);for(const auto&n:names){std::vector<double>v;for(auto&s:samples_)if(s.first==n)v.push_back(s.second);if(v.empty())continue;std::sort(v.begin(),v.end());double p50=v[v.size()/2],p95=v[(v.size()*95)/100],p99=v[(v.size()*99)/100];f<<n<<"_count,"<<v.size()<<"\n";f<<n<<"_p50_ms,"<<p50<<"\n";f<<n<<"_p95_ms,"<<p95<<"\n";f<<n<<"_p99_ms,"<<p99<<"\n";f<<n<<"_max_ms,"<<v.back()<<"\n";}return true;}
long RuntimeTelemetry::currentRssKb(){
    std::ifstream f("/proc/self/status"); std::string line;
    while(std::getline(f,line)) {
        if(line.rfind("VmRSS:",0)==0) {
            std::stringstream ss(line.substr(6)); long v=0; ss>>v; return ss ? v : -1;
        }
    }
    return -1;
}
long RuntimeTelemetry::peakRssKb(){struct rusage u; if(getrusage(RUSAGE_SELF,&u)==0) return u.ru_maxrss; return -1;}
void FailureDiagnostics::record(double t,const std::string&e,const std::string&r,bool i){std::lock_guard<std::mutex>l(mutex_);if(events_.size()>=512)events_.pop_front();events_.push_back({t,e,r,i});}
bool FailureDiagnostics::writeCsv(const std::string&p)const{std::lock_guard<std::mutex>l(mutex_);std::ofstream f(p.c_str());if(!f)return false;f<<std::setprecision(17);f<<"timestamp,event,reason,inferred\n";for(auto&e:events_)f<<e.stamp<<","<<e.event<<","<<e.reason<<","<<e.inferred<<"\n";f<<"# event_capacity,512\n";f<<"# events_retained,"<<events_.size()<<"\n";return true;}
bool KeyframeBackpressure::allow(int q,bool unstable,bool init){if(q>=high_)pressured_=true;else if(q<=low_)pressured_=false;return init||unstable||!pressured_;}
}
