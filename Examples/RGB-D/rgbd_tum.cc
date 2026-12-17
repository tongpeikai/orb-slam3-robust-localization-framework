/**
* This file is part of ORB-SLAM3
*
* Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
* Copyright (C) 2014-2016 Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
*
* ORB-SLAM3 is free software: you can redistribute it and/or modify it under the terms of the GNU General Public
* License as published by the Free Software Foundation, either version 3 of the License, or
* (at your option) any later version.
*
* ORB-SLAM3 is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even
* the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
* GNU General Public License for more details.
*
* You should have received a copy of the GNU General Public License along with ORB-SLAM3.
* If not, see <http://www.gnu.org/licenses/>.
*/

#include<iostream>
#include<algorithm>
#include<fstream>
#include<chrono>
#include<zlib.h>
#include<cstdint>
#include<cstring>
#include<cstdlib>

#include<opencv2/core/core.hpp>
#include<opencv2/imgproc.hpp>

#include<System.h>

using namespace std;

void LoadImages(const string &strAssociationFilename, vector<string> &vstrImageFilenamesRGB,
                vector<string> &vstrImageFilenamesD, vector<double> &vTimestamps);

// Minimal PNG reader for the TUM RGB-D 8-bit RGB / 16-bit gray files. This
// keeps the headless benchmark independent of OpenCV's optional codec stack.
static bool ReadTumPng(const string &path, cv::Mat &out)
{
    ifstream f(path.c_str(), ios::binary); if(!f) return false;
    vector<unsigned char> b((istreambuf_iterator<char>(f)), istreambuf_iterator<char>());
    const unsigned char sig[8]={137,80,78,71,13,10,26,10};
    if(b.size()<33 || memcmp(b.data(),sig,8)!=0) return false;
    uint32_t w=0,h=0; int bit=0,type=0; vector<unsigned char> idat;
    size_t p=8;
    auto u32=[&](size_t q){return (uint32_t(b[q])<<24)|(uint32_t(b[q+1])<<16)|(uint32_t(b[q+2])<<8)|uint32_t(b[q+3]);};
    while(p+12<=b.size()) { uint32_t n=u32(p); string t((char*)&b[p+4],4); if(p+12+n>b.size()) return false;
        if(t=="IHDR") { w=u32(p+8); h=u32(p+12); bit=b[p+16]; type=b[p+17]; if(bit!=8&&bit!=16) return false; }
        else if(t=="IDAT") idat.insert(idat.end(),b.begin()+p+8,b.begin()+p+8+n);
        else if(t=="IEND") break;
        p+=12+n;
    }
    int channels=(type==0?1:(type==2?3:(type==6?4:0))); if(!w||!h||!channels||idat.empty()) return false;
    size_t rowBytes=size_t(w)*channels*(bit/8), rawSize=(rowBytes+1)*h; vector<unsigned char> raw(rawSize); uLongf got=rawSize;
    if(uncompress(raw.data(),&got,idat.data(),idat.size())!=Z_OK || got!=rawSize) return false;
    vector<unsigned char> pixels(size_t(w)*h*channels*(bit/8)); size_t stride=rowBytes; int bpp=channels*(bit/8);
    for(uint32_t y=0;y<h;++y) { unsigned char* dst=&pixels[y*stride]; const unsigned char* src=&raw[y*(stride+1)+1]; int filter=raw[y*(stride+1)];
        for(size_t x=0;x<stride;++x) { int a=x>=size_t(bpp)?dst[x-bpp]:0; int up=y?pixels[(y-1)*stride+x]:0; int ul=(y&&x>=size_t(bpp))?pixels[(y-1)*stride+x-bpp]:0; int v=src[x];
            if(filter==1)v+=a; else if(filter==2)v+=up; else if(filter==3)v+=(a+up)/2; else if(filter==4){int q=a+up-ul,pa=abs(q-a),pb=abs(q-up),pc=abs(q-ul);v+=pa<=pb&&pa<=pc?a:(pb<=pc?up:ul);} dst[x]=static_cast<unsigned char>(v&255); }
    }
    if(bit==8 && channels==3) { out.create(h,w,CV_8UC3); for(uint32_t y=0;y<h;++y)for(uint32_t x=0;x<w;++x){const unsigned char*s=&pixels[(y*w+x)*3];cv::Vec3b&d=out.at<cv::Vec3b>(y,x);d=cv::Vec3b(s[2],s[1],s[0]);} }
    else if(bit==8 && channels==1) { out=cv::Mat(h,w,CV_8UC1,pixels.data()).clone(); }
    else if(bit==16 && channels==1) { out.create(h,w,CV_16UC1); for(uint32_t y=0;y<h;++y)for(uint32_t x=0;x<w;++x){const unsigned char*s=&pixels[(y*w+x)*2];out.at<unsigned short>(y,x)=static_cast<unsigned short>((s[0]<<8)|s[1]);} }
    else return false;
    return true;
}

int main(int argc, char **argv)
{
    if(argc != 5)
    {
        cerr << endl << "Usage: ./rgbd_tum path_to_vocabulary path_to_settings path_to_sequence path_to_association" << endl;
        return 1;
    }

    // Retrieve paths to images
    vector<string> vstrImageFilenamesRGB;
    vector<string> vstrImageFilenamesD;
    vector<double> vTimestamps;
    string strAssociationFilename = string(argv[4]);
    LoadImages(strAssociationFilename, vstrImageFilenamesRGB, vstrImageFilenamesD, vTimestamps);

    // Check consistency in the number of images and depthmaps
    int nImages = vstrImageFilenamesRGB.size();
    if(vstrImageFilenamesRGB.empty())
    {
        cerr << endl << "No images found in provided path." << endl;
        return 1;
    }
    else if(vstrImageFilenamesD.size()!=vstrImageFilenamesRGB.size())
    {
        cerr << endl << "Different number of images for rgb and depth." << endl;
        return 1;
    }

    // Create SLAM system. It initializes all system threads and gets ready to process frames.
    ORB_SLAM3::System SLAM(argv[1],argv[2],ORB_SLAM3::System::RGBD,true);
    float imageScale = SLAM.GetImageScale();

    // Vector for tracking time statistics
    vector<float> vTimesTrack;
    vTimesTrack.resize(nImages);

    cout << endl << "-------" << endl;
    cout << "Start processing sequence ..." << endl;
    cout << "Images in the sequence: " << nImages << endl << endl;

    // Main loop
    cv::Mat imRGB, imD;
    const char* faultEnv=std::getenv("ORBSLAM3_FAULT");
    const string fault=faultEnv?faultEnv:"";
    const int faultStart=std::getenv("ORBSLAM3_FAULT_START")?std::atoi(std::getenv("ORBSLAM3_FAULT_START")):100;
    const int faultEnd=std::getenv("ORBSLAM3_FAULT_END")?std::atoi(std::getenv("ORBSLAM3_FAULT_END")):120;
    cv::Mat previousRgb, previousDepth;
    double previousTimestamp=0;
    for(int ni=0; ni<nImages; ni++)
    {
        // Read image and depthmap from file
        if(!ReadTumPng(string(argv[3])+"/"+vstrImageFilenamesRGB[ni],imRGB) ||
           !ReadTumPng(string(argv[3])+"/"+vstrImageFilenamesD[ni],imD)) { cerr << "PNG read failed at " << ni << endl; continue; }
        double tframe = vTimestamps[ni];

        const bool inject=(ni>=faultStart && ni<faultEnd && !fault.empty());
        if(inject && fault=="drop") { vTimesTrack[ni]=0; continue; }
        if(inject && fault=="duplicate" && !previousRgb.empty()) { imRGB=previousRgb.clone(); imD=previousDepth.clone(); tframe=previousTimestamp; }
        else if(inject && fault=="timestamp" && !previousRgb.empty()) tframe=previousTimestamp;
        else if(inject && fault=="brightness") imRGB.convertTo(imRGB,-1,0.55,-25);
        else if(inject && fault=="blur") cv::GaussianBlur(imRGB,imRGB,cv::Size(11,11),3.0);
        else if(inject && fault=="occlusion") imRGB(cv::Rect(imRGB.cols/3,imRGB.rows/3,imRGB.cols/5,imRGB.rows/5))=cv::Scalar::all(0);

        if(imRGB.empty())
        {
            cerr << endl << "Failed to load image at: "
                 << string(argv[3]) << "/" << vstrImageFilenamesRGB[ni] << endl;
            return 1;
        }

        if(imageScale != 1.f)
        {
            int width = imRGB.cols * imageScale;
            int height = imRGB.rows * imageScale;
            cv::resize(imRGB, imRGB, cv::Size(width, height));
            cv::resize(imD, imD, cv::Size(width, height));
        }

#ifdef COMPILEDWITHC11
        std::chrono::steady_clock::time_point t1 = std::chrono::steady_clock::now();
#else
        std::chrono::monotonic_clock::time_point t1 = std::chrono::monotonic_clock::now();
#endif

        // Pass the image to the SLAM system
        SLAM.TrackRGBD(imRGB,imD,tframe);
        previousRgb=imRGB; previousDepth=imD; previousTimestamp=tframe;

#ifdef COMPILEDWITHC11
        std::chrono::steady_clock::time_point t2 = std::chrono::steady_clock::now();
#else
        std::chrono::monotonic_clock::time_point t2 = std::chrono::monotonic_clock::now();
#endif

        double ttrack= std::chrono::duration_cast<std::chrono::duration<double> >(t2 - t1).count();

        vTimesTrack[ni]=ttrack;

        // Wait to load the next frame
        double T=0;
        if(ni<nImages-1)
            T = vTimestamps[ni+1]-tframe;
        else if(ni>0)
            T = tframe-vTimestamps[ni-1];

        if(ttrack<T)
            usleep((T-ttrack)*1e6);
    }

    // Stop all threads
    SLAM.Shutdown();

    // Tracking time statistics
    sort(vTimesTrack.begin(),vTimesTrack.end());
    float totaltime = 0;
    for(int ni=0; ni<nImages; ni++)
    {
        totaltime+=vTimesTrack[ni];
    }
    cout << "-------" << endl << endl;
    cout << "median tracking time: " << vTimesTrack[nImages/2] << endl;
    cout << "mean tracking time: " << totaltime/nImages << endl;

    // Save camera trajectory
    SLAM.SaveTrajectoryTUM("CameraTrajectory.txt");
    SLAM.SaveKeyFrameTrajectoryTUM("KeyFrameTrajectory.txt");   

    return 0;
}

void LoadImages(const string &strAssociationFilename, vector<string> &vstrImageFilenamesRGB,
                vector<string> &vstrImageFilenamesD, vector<double> &vTimestamps)
{
    ifstream fAssociation;
    fAssociation.open(strAssociationFilename.c_str());
    while(!fAssociation.eof())
    {
        string s;
        getline(fAssociation,s);
        if(!s.empty())
        {
            stringstream ss;
            ss << s;
            double t;
            string sRGB, sD;
            ss >> t;
            vTimestamps.push_back(t);
            ss >> sRGB;
            vstrImageFilenamesRGB.push_back(sRGB);
            ss >> t;
            ss >> sD;
            vstrImageFilenamesD.push_back(sD);

        }
    }
}
