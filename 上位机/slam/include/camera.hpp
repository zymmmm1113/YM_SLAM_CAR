#ifndef __SLAM_CAMERA__
#define __SLAM_CAMERA__
#include "common.hpp"
#include "opencv4/opencv2/opencv.hpp"
#include "opencv4/opencv2/highgui.hpp"
#include <filesystem>
#include <iostream>
#include "config.hpp"
namespace YM_SLAM{
    class Camera{
        public:
        void Camera_Init();

        void Write_down(std::string file_path1,std::string file_path2);

        void Show_camera();

        bool Grab_steamer(cv::Mat& l,cv::Mat& r,double& t);
        cv::Mat frame1,frame2;
        private:
        int camera1_id,camera2_id;
        cv::VideoCapture cap1,cap2;
        int width,height;
        

    };
}






#endif