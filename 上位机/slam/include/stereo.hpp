#ifndef __STEREO_H__
#define __STEREO_H__
#include "common.hpp"
#include "config.hpp"
/*
    双目测距,极线约束
*/

namespace YM_SLAM{
    class Stereo{
        public:
        void Stereo_Init(Mat33f K1,Mat33f K2,Mat33f R_,Vec3f T);
        bool bilinear_interput(const cv::Mat&img,float x,float y,float& v);
        bool get_depth(const cv::Point2d left_pt,cv::Point2i right_pt,float& depth);
        bool SAD(const cv::Mat& left_img,const cv::Mat& right_img,const cv::Point2i left_pt,cv::Point2i& right_pt);
        private:
        Mat33f left_K,right_K,R;
        Vec3f Translation;
        Mat33f E,F,fanduichen,K_r_final,K_l_final;
        int kernel_SAD;
        int search_range = 128;

    };
}

#endif