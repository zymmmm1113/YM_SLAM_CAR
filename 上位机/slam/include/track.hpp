#ifndef __TRACK_H__
#define __TRACK_H__
#include "config.hpp"
#include "common.hpp"

namespace YM_SLAM{
    class Track{
        public:
        void Track_Init();
        int Track_Single_Frame(const Mat& img_pre,const Mat& img_cur);
        
        bool LK(const cv::Mat& Last_Frame,const cv::Mat& current_frame,
                    const cv::Point2f pt,cv::Point2f& d);
        bool bilinear_interput(const cv::Mat&img,float x,float y,float& v,float& gx,float& gy) const;
        private:
        
        
        int Window;
        int max_Iterations;
        float ex_threshold;
        float MinEig;

        
    };
}
#endif