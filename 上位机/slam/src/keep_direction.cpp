#include "keep_direction.hpp"
#include <algorithm>
#include <cmath>


namespace YM_SLAM{
//世界坐标系下底盘坐标系的姿态 PB = R_Bc * PC
    static const Mat33 R_BC = (Mat33()<<  0,  0, 1,
                                        -1,  0, 0,
                                        0, -1, 0).finished();
    
    Vec3 Keep_direction::get_target(){
        target_pw = Config::GetEigen<Vec3>("target_pw");
        return target_pw;
    }
    void Keep_direction::setHeading(double v){
        mode_ = HEADING_HOLD;
        Hold_v = v;
        heading_tarck = false;
    }

    void Keep_direction::setGo2target(const Vec3& goal_w,double tol){
        mode_ = Go2target;
        target_pw = goal_w;
        target_v = tol;
    }

    BaseCmd Keep_direction::update(const Frame& f,bool pose_ok){
        
        BaseCmd c;

        if(!pose_ok){
            static int cnt = 0;
            if(cnt++ % 20 == 0) LOGW<<"位姿丢失";
            
            has_last = false;
            return c;
        }
        //防跳变
        if(has_last){
            const double dt = (f.t_cw - t_last_).norm();
            const double dr = Rotation::Angle(f.R,R_last_);
            if(dt > 0.30 || dr > 0.50){
                LOGW<<"位姿跳变 dt = "<<dt<<"m dr=" << dr << "r ad";
                has_last = false;
                heading_tarck = false;
                return c;
            }
        }
        //相机光心在世界系
        const Vec3 C_w = -f.R.transpose() * f.t_cw;

        //差分测速
        const auto now = std::chrono::steady_clock::now();
        if(has_last){
            const double dt = std::chrono::duration<double>(now-t_last_clock_).count();
            if(dt > 1e-3 && dt < 0.5){
                //dt会把噪声放大dt倍，去alpha = 0.8做滤波可以将频率高于0.5Hz的速度变化滤掉
                const Vec3 v_w = (C_w - C_w_last_) / dt; //世界系速度
                const Vec3 v_b = R_BC * (f.R*v_w);  //底盘系速度
                if(v_b.norm()<2.0*v_max_){
                    v_ = 0.80 * v_ + 0.20 * v_b; //1阶低通,会有滞后，滞后较大会造成振荡，振荡过于剧烈调低0.8
                }else{
                    LOGW << "速度毛刺 v="<<v_b.norm()<<" m/s,丢弃";
                }
                
            }
        }

        //底盘前进方向
        const Vec3 forward_c = R_BC.transpose() * Vec3(1,0,0);
        const Vec3 forward_w = f.R.transpose() * forward_c;

        
        if(mode_ == HEADING_HOLD){
            //第一次进入
            if(!heading_tarck){
                hold_direction = forward_w;
                heading_tarck = true;
            }
            //吧当前航向转回底盘，看看偏离了多少
            const Vec3 forward_b = R_BC*(f.R * hold_direction);
            
            const double err_yaw = std::atan2(forward_b.y(),forward_b.x());

            c.mode = 1;
            c.vx = Hold_v;
            c.wz = k_yaw_ * err_yaw;//偏离控制，；增益放大让他具有一定加速度，不会无限逼近

        }
        else if(mode_ == Go2target){
            const Vec3 d_w = target_pw - C_w;      //世界系偏差
            const Vec3 d_b = R_BC * (f.R * d_w);   //底盘系偏差

            const double rho = std::hypot(d_b.x(),d_b.y());//水平距离
            const double alpha = std::atan2(d_b.y(),d_b.x());//目标方位角

            if(rho < target_v){
                c.mode = 0;
                
                c.wz = 0.0;
            }else{
                c.mode = 1;
                
                const double v_floor = 0.06;
                c.vx = std::max(k_rho_ * rho,v_floor);
                //半径转向，避免原地转
                const double R_min = 0.30;
                const double wz_lim = c.vx / R_min; //该速度下的转速上限
                c.wz = std::clamp(k_alpha_ * alpha,-wz_lim,wz_lim);

            }
        }
        //钳位
        c.vx = std::clamp(c.vx,-v_max_,v_max_);
        c.wz = std::clamp(c.wz,-w_max_,w_max_);
        //stop需要更新，避免拿之前的位姿做判断
        R_last_ = f.R;
        t_last_ = f.t_cw;
        C_w_last_ = C_w;
        t_last_clock_ = now;
        has_last = true;

        return c;

    }

}