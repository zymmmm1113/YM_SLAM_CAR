#ifndef __STEREO_RECT_H__
#define __STEREO_RECT_H__
#include "config.hpp"
#include "common.hpp"


//双目较正，在tool之前初始化，tool利用传值回调初始化
namespace YM_SLAM{
    class Stereo_Rect{
        public:
        void Stereo_Rect_Init(Mat33f& K_new,float& baseline);
        void Undistort(const Vec3f& p,const Mat33f& K,const Vec5& D,
                        Vec2f& out) const;
        void Build_map();
        void Remap_Fast(const cv::Mat& src,cv::Mat& dst,int id,int cn) const;
        private:
        cv::Mat map1,map2;
        int width_,height_;
        Mat33f K1,K2,K_new_;
        Mat33f R,R_rect;
        Vec3f T;
        Vec5  D1,D2;
        
    };
}

#endif