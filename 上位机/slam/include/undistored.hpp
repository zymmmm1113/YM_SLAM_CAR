#ifndef __SLAM_TOOL__
#define __SLAM_TOOL__
#include "common.hpp"
#include "config.hpp"
#include "tool.hpp"
#include "camera.hpp"
#include <opencv4/opencv2/opencv.hpp>
//没有立体校正,单目
//初始化需要在tool之后
namespace YM_SLAM{

    class UD{
        public:
        void UD_Init();
        void Build_map(int height,int width);
        void Remap(cv::Mat& src,cv::Mat& dst,int id);
        //双线性插值，img：原图像，xy，需要插值的图像坐标
        bool Bilinear_Interpolation(cv::Mat& img,float x,float y,float& output);
        //畸变矫正
        void Undistored(float x,float y,int id,cv::Point2f& output);
        
        
        private:
        
        int h,w;
        Vec5 D1,D2;
        float k11,k12,k13,p11,p12,fx_1,fy_1,cx_1,cy_1;
        float k21,k22,k23,p21,p22,fx_2,fy_2,cx_2,cy_2;
        cv::Mat map1,map2;
        Mat33f K1,K2;
    };

}



#endif