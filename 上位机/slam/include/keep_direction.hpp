#ifndef __KEEP_DIRECTION_H__
#define __KEEP_DIRECTION_H__
#include <chrono>
#include "common.hpp"
#include "config.hpp"
#include "frame.hpp"
#include "R_vector2matrix.hpp"
//方向与速度控制，
//1.保持航向，巡航
//2.朝目标点移动
namespace YM_SLAM{
    //为了避免纯旋转，仅保留x方向的速度
    struct BaseCmd{
        double vx = 0.0;
        double wz = 0.0;
        int mode = 0;
    };
    class Keep_direction{
        public:
        Vec3 get_target();
        enum Mode{STOP = 0,HEADING_HOLD = 1,Go2target = 2};

        void setStop(){mode_ = STOP;has_last = false;heading_tarck = false;}
        void setHeading(double v = 0.15);
        void setGo2target( const Vec3& goal_w,double tol = 0.50);
        BaseCmd update(const Frame& f,bool pose_ok);
        const Vec3& measuredV()const{return v_;};
        private:
        Mode mode_ = STOP;
        Vec3 target_pw = Vec3::Zero(); //目标点
        double target_v = 0.15;//朝目标运动速度
        
        double Hold_v = 0.15;//巡航速度

        Vec3 hold_direction = Vec3(0,0,1);//保持航向 参考航向
        //航向进入heading的时候捕获一次，之后一直朝那走
        bool heading_tarck = false;
        //位姿历史
        bool has_last = false;
        Mat33 R_last_ = Mat33::Identity();
        Vec3 t_last_ = Vec3::Zero();
        Vec3 C_w_last_ = Vec3::Zero();//上一帧相机光心 

        Vec3 v_ = Vec3::Zero();//低通滤波之后的底盘速度

        //两相机时间戳右100ms,需要定义t
        std::chrono::steady_clock::time_point t_last_clock_;

        //限幅
        double v_max_ = 0.70;//前进速度
        double w_max_ = 0.80;//转向角速度
        double k_yaw_ = 1.20;//航向增益 wz = k_yaw * 航向误差(rad)
        double k_rho_ = 0.80;//距离增益，vx = k_rho_ * 到目标的距离
        double k_alpha_ = 1.80;//方位增益 wz = k_alpha * 目标方位(rad)

        BaseCmd last_cmd_;
        int lost_ = 0;

    };
}


#endif