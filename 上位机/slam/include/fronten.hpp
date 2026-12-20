#ifndef __FRONTEN_H__
#define __FRONTEN_H__
#include <thread>
#include <mutex>
#include <atomic>
#include <condition_variable>

#include "common.hpp"
#include "config.hpp"
#include "frame.hpp"
#include "stereo.hpp"
#include "track.hpp"
#include "imporve.hpp"
#include "stereo_rect.hpp"
#include "R_vector2matrix.hpp"
#include "tool.hpp"
#include "backen.hpp"
namespace YM_SLAM{
    class Fronten{
        public:
        Fronten() = default;
        //析构函数，在对象生命周期结束后自动清理工作释放内存、关闭文件、释放锁
        ~Fronten(){Stop();}  //析构时自动停止后端线程

        void Init();
        void Stop();
        bool Process(double t,const cv::Mat& L,const cv::Mat& R);

        // 最近一帧结果，给 Viewer 用
        const Frame& Current() const { return frame_; }

        //避障模块
        const cv::Mat& Get_l8()const {return imgl8_;}
        const cv::Mat& Get_r8()const {return imgr8_;}
        const Mat33f& Get_K()const {return K_new;}
        float baselinem()const {return baseline * 0.001f ;}

        private:


        //图像预处理
        void Rectify(const cv::Mat& L,const cv::Mat& r);
        //角点提取
        void DetectNew();
        //LK 实际值
        void LK_Track();
        //重投影 预测值
        void TrackStereo();
        //相机坐标系点转化为世界坐标系给下一帧用
        void getNewMappoint();
        void examin_error();
        //PnP初值 + jacobi优化
        bool Estimate_T();

        bool NeedNewKeyFrame()const;

        void InsertKeyFrame();
        

        bool has_pnp = false;
        Stereo_Rect rect_;
        Track track_;
        Stereo stereo_;
        Imporve_T imporve_;
        Tool tool_;
        Rotation rotation_;

        Mat33f K_new;
        float baseline = 0.0f;//m
        int max_cnt = 150;//特征点上限
        float min_dist = 1.0f;//特征点间隔

        cv::Mat imgl_,imgr_;        // CV_32F [0,1]，给 LK / SAD 用
        cv::Mat imgl8_,imgr8_;      // CV_8U   [0,255]，给 GFTTDetector 用
        cv::Mat pre_l;
        std::vector<Feature> feats_;
        int next_id = 0;
        Mat33 R_cw_; //世界->相机,世界坐标系下相机坐标的姿态，Pc = R * Pw
        Vec3 t_cw_;
        Frame frame_;

        int frame_id_  =  0;//当前帧
        int life_ = 25;     //帧寿命，用来丢弃旧帧
        int n_new_ = 6;     //每帧新增预算

        int next_mp_id_ = 0;//Mappoint自增id
        float max_depth_ = 30.0f;
        float max_error_ = 4.0f;//重投影阈值
        double fx = 0, fy = 0, cx = 0, cy = 0;   // 用 double，int 会把 963.28 截成 963

        std::map<int,MapPointPtr> mappoints_; //所有地图点
        std::map<int,FramePtr> keyframes_; //所有关键帧

        float percent_kf = 0.75;//关键帧判断阈值，特征点小于max_cnt*percent_kf就插入关键帧
        double kf_min_t = 0.1;//关键帧判断阈值，平移大于kf_min_t就插入关键帧
        double kf_min_r = 0.3;//关键帧判断阈值，旋转大于kf_min_r就插入关键帧
        int kf_max = 30;//关键帧判断阈值，超过kf_max帧就插入关键帧
        int last_keyframe_id_ = 0;//最近关键帧id
        int next_kf_id = 0;
        int last_kf_id = 0;//最经关键帧对应的常规帧号
        int Window;//LK窗口大小
        

        //后端线程
        void BackendLoop();
        void RequestBA(int kf_begin,int kf_end);

        Backend backend_;
        std::thread ba_therad_;
        std::mutex map_mutex_; //锁，阻塞后端，保护keyframe和mappoint在深拷贝和写回的时候不出错
        std::condition_variable ba_cv_;
        std::atomic<bool> ba_quit_{false};
        std::atomic<bool> ba_request_{false};
        std::atomic<int>  ba_busy_{0};
        int ba_kf_begin_ = 0;
        int ba_kf_end_   = 0;
    };
}

#endif