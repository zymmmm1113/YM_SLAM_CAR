#ifndef __SLAM__TOOL__
#define __SLAM__TOOL__
#include "common.hpp"
#include "config.hpp"

namespace YM_SLAM{
    class Tool{
        
        public:
        static void Tool_Init();
        static void Tool_Init(Mat33f K1_,Mat33f K2_);
        //世界坐标转uv坐标系
        static Vec3 world_2_uv(Vec3 camera_pt,int id);
        //uv转相机坐标系
        static Vec3f uv_2_camera(int x,int y,int id);
        //相机坐标系转uv
        static cv::Point2f camera_2_uv(cv::Point2f camera_pt,int id);
        //读取对应相机内参矩阵
        static float fx_1,fy_1,cx_1,cy_1;
        static float fx_2,fy_2,cx_2,cy_2;
        private:
        static Mat33f K1,K2;
        

    };

}

#endif