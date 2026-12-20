#ifndef __FRAME_H__
#define __FRAME_H__
#include "common.hpp"
#include "mappoint.hpp"
namespace YM_SLAM{

struct Feature {
    int   id        = -1;
    int   track_cnt = 0;     // 跟踪的帧数
    int   birth = 0;         //出生帧号
    cv::Point2f uv;          // 左目（校正后）
    cv::Point2f uv_r;        // 右目（校正后）
    cv::Point2f vel;         // 像素速度
    float depth     = -1.f;  // 米
    
    float disp_prev = -1.0f;        //上一帧视差

    MapPointPtr mp = nullptr;
};

struct Frame {
    int id = 0;//关键帧回访id
    double t = 0.0;
    cv::Mat img_l, img_r;
    std::vector<Feature> feats;
    Mat33 R = Mat33::Identity();      // T_cw：世界 -> 相机世界坐标系下相机坐标的姿态，Pc = R * Pw
    Vec3  t_cw = Vec3::Zero();
    bool  is_keyframe = false;

    cv::Mat img_l8,img_r8;//重投影，可视化
    cv::Mat imgl,imgr;//CV_32F [0,1],给LK用
};
    using FramePtr = std::shared_ptr<Frame>;
}
#endif