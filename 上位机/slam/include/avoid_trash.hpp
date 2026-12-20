//避障模块
#ifndef __CIRCLE_TRASH_H__
#define __CIRCLE_TRASH_H__
#include <cstdint>
#include "common.hpp"
#include "config.hpp"
#include "keep_direction.hpp"   //basecmd
#include "stereo.hpp"           //SAD
#include "track.hpp"            //LK，bilinear_interput


namespace YM_SLAM{
    //纵向边缘在相机系下的位置
    struct trash_edges{
        float u = 0.0f;//左图像素坐标系边缘列
        float v = 0.0f;//左图像素坐标系边缘行
        float disp = 0.0f;//视差
        float X = 0.0f;//相机系x，向右为正
        float Y = 0.0f;//相机系y，向下为正
        float Z = 0.0f;//相机系z，向前为正
        bool in_path = false;
    };
    struct EdgeComp{
        int x0 = 0,y0 = 0;
        int w = 0,h = 0;
        int area = 0;
        float cx = 0.0f;
        float cy = 0.0f;
    };
    class Edgedetector{
        public:
        void Init(const Mat33f& K,float baseline_m);//从rect中导入
        void Detect(const cv::Mat& l,const cv::Mat& r);//使用的是8U灰度图
        
        const std::vector<trash_edges>& Edges() const{return edges_;}
        
        bool HasOb() const {return has_ob_;}
        float Obs_X() const { return obs_x_;}
        float Obs_Z() const {return obs_z_;}

        private:
        //CV_8U梯度采样
        static bool Bilinear8U(const cv::Mat& img,float x,float y,float& v,float& gx,float& gy);
        //2*2谱分解  
        static void pu(float Ixx,float Ixy,float Iyy,
                        float& lam1,float& lam2,float& dx,float& dy);
        
        //结构张量
        void StructM(const cv::Mat& imgF,int sw,int sh,
                        std::vector<float>& Ixx,std::vector<float>& Ixy,std::vector<float>& Iyy);
        //连通域,将普分解得到的一个个代表纵向边缘的点连通成线，测距的时候就只用测一个点
        void Label(const std::vector<uint8_t>& mask,int w,int h,std::vector<EdgeComp>& comps);

        float fx_ = 0.0f,fy_ = 0.0f,cx_ = 0.0f,cy_ = 0.0f;
        float baseline_ = 0.0f;

        int win_ = 9;//加权平均窗口边长
        float lam1_min_ = 760.0f;//lamuda1下限制
        float lam_ratio_ = 4.0f;//lamuda1/lamuda2，一大一小才是边缘
        float angle_max_deg_ = 20.0f;//主梯度方向与x轴最大夹角

        int min_height_ = 12;//连通域最小高度
        int min_area_ = 30; //连通域点面积
        int max_width_ = 14;//连通域最大宽度
        int max_edges_ = 40;//每帧最多处理几条边缘

        float car_width_ = 0.15f;//车身宽度m
        float car_safe_ = 0.10f;//安全余量
        float cam_x_ = 0.04f;//左相机相对于车体的横向偏移
        float z_max_ = 1.2f;//超过该深度暂时不算障碍
        float z_min_ = 0.15f;//小于该深度不可信

        // 中间缓存
        std::vector<float> val_,gxf_,gyf_; // 每采样点的 灰度/梯度
        std::vector<float> jxx_,jxy_,jyy_; // 结构张量  Ixx,Ixy,Iyy
        cv::Mat imgL32_,imgR32_;           // CV_32F[0,1]，给 SAD/LK
        std::vector<uint8_t> mask_;        // 纵向边缘掩码,是边缘点 = 1
        std::vector<int> label_;           // 连通域编号
        std::vector<int> stack_;           // 连通域显式栈,存储像素下标
        std::vector<EdgeComp> comps_;      // 连通域结果

        Stereo stereo_;
        Track track_;
        std::vector<trash_edges> edges_;//所有的纵向边缘
        bool has_ob_ = false;//是否观测到路径上的障碍
        float obs_x_ = 0.0f;//最近的障碍X
        float obs_z_ = 0.0f;//最近的障碍Z


    };
    class Avoider{
        public:
        void Init();
        BaseCmd Apply(const BaseCmd& ctrl,const Edgedetector& Ed,double now_s);
        private:
        double w_avoid_ = 0.2f;//避让角速度
        double v_avoid_ = 0.15f;//避让前进速度上限
        float z_stop_ = 0.25f;//太近原地平移
        float clear_time_ = 0.3f;//连续多久没有避让才停止避让

        bool avoiding_ = false;
        int dir_ = 0;   //+1左转，-1右转
        double t_obs_ = 0.0;
        double t_start_ = 0.0;
    };
}

#endif