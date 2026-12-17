#include "Viewer.h"
#include "FrameDrawer.h"
#include "MapDrawer.h"

namespace ORB_SLAM3 {
FrameDrawer::FrameDrawer(Atlas* a):both(false),mpAtlas(a),N(0),mbOnlyTracking(false),mnTracked(0),mnTrackedVO(0),mState(0),mThDepth(0){}
cv::Mat FrameDrawer::DrawFrame(float){return cv::Mat();}
cv::Mat FrameDrawer::DrawRightFrame(float){return cv::Mat();}
void FrameDrawer::DrawTextInfo(cv::Mat&,int,cv::Mat&){}
void FrameDrawer::Update(Tracking*){}

MapDrawer::MapDrawer(Atlas* a,const string&,Settings*):mpAtlas(a){}
void MapDrawer::newParameterLoader(Settings*){}
bool MapDrawer::ParseViewerParamFile(cv::FileStorage&){return true;}
void MapDrawer::DrawMapPoints(){}
void MapDrawer::DrawKeyFrames(const bool,const bool,const bool,const bool){}
void MapDrawer::DrawCurrentCamera(pangolin::OpenGlMatrix&){}
void MapDrawer::SetCurrentCameraPose(const Sophus::SE3f&){}
void MapDrawer::SetReferenceKeyFrame(KeyFrame*){}
void MapDrawer::GetCurrentOpenGLCameraMatrix(pangolin::OpenGlMatrix&,pangolin::OpenGlMatrix&){}

Viewer::Viewer(System*,FrameDrawer*,MapDrawer*,Tracking*,const string&,Settings*):both(false),mbStopTrack(false),mbStopRequested(false),mbStopped(false),mbFinishRequested(false),mbFinished(false){}
void Viewer::newParameterLoader(Settings*){}
bool Viewer::ParseViewerParamFile(cv::FileStorage&){return true;}
void Viewer::Run(){SetFinish();}
void Viewer::RequestFinish(){mbFinishRequested=true;}
bool Viewer::CheckFinish(){return mbFinishRequested;}
void Viewer::SetFinish(){mbFinished=true;}
bool Viewer::isFinished(){return mbFinished;}
void Viewer::RequestStop(){mbStopRequested=true;mbStopped=true;}
bool Viewer::isStopped(){return mbStopped;}
bool Viewer::Stop(){return mbStopRequested;}
bool Viewer::isStepByStep(){return false;}
void Viewer::Release(){mbStopped=false;mbStopRequested=false;}
}
