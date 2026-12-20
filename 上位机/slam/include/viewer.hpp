#ifndef __VIEWER_H__
#define __VIEWER_H__
#include <memory>
#include <string>
#include "common.hpp"
#include <opencv4/opencv2/opencv.hpp>
#include "frame.hpp"
#include "pangolin/pangolin.h"
#include "GL/gl.h"

namespace YM_SLAM{
    class Viewer{
        public:
        Viewer();
        ~Viewer();
        //禁用拷贝
        Viewer(const Viewer&) = delete;
        Viewer& operator=(const Viewer&) = delete;

        void Init(int win_w = 1400,int win_h = 800,
                const std::string& title = "Stereo V0");
        //渲染一帧,pose_ok = false不追加轨迹
        void Render(const Frame& f,bool pose_ok = true);
        
        bool ShouldQuit() const;

        void Clear();//晴空轨迹
        const std::vector<Vec3>& Trajectory() const;
        
        private:
        struct Impl;
        std::unique_ptr<Impl> impl_;
    };
}

#endif