#ifndef __MAPPOINT_H__
#define __MAPPOINT_H__

#include <memory>
#include "common.hpp"

namespace YM_SLAM{
    struct MapPoint{
        int id = -1;
        Vec3 Pw = Vec3::Zero();       //固定世界坐标
        float z0 = -1.0f;             //立体深度

        std::map<int,cv::Point2f> obs_l;//左相机关键帧  cv::Point2f 地图点在该帧下的观测坐标
        std::map<int,cv::Point2f> obs_r;//右相机关键帧  cv::Point2f 地图点在该帧下的观测坐标

        int success = 0;              //同一地图点的追踪次数
        int last_frame = -1;          //最近一次被观测帧号
        int bad_cnt = 0;              
        bool bad = false;
        float err_avg = 0.0f; //平滑重投影误差

        EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    };

    using MapPointPtr = std::shared_ptr<MapPoint>;
}


#endif