#include "avoid_trash.hpp"
#include <cmath>
#include <algorithm>

namespace YM_SLAM{
    //CV_8U版本灰度插值+梯度采样
    bool Edgedetector::Bilinear8U(const cv::Mat& img,float x,float y,float& v,float& Ix,float& Iy){
        if(x < 0.0f || x >= img.cols - 1 || y < 0.0f || y >= img.rows - 1) return false;
        const int x0 = (int)x;             // 左上角像素列
        const int y0 = (int)y;             // 左上角像素行
        const float dx = x - x0;           // x 小数部分
        const float dy = y - y0;           // y 小数部分
        const uchar* r0 = img.ptr<uchar>(y0)     + x0;
        const uchar* r1 = img.ptr<uchar>(y0 + 1) + x0;
        const float p00 = r0[0], p10 = r0[1];      // 左上、右上
        const float p01 = r1[0], p11 = r1[1];      // 左下、右下

        v  = (1.0f-dy)*((1.0f-dx)*p00 + dx*p10) + dy*((1.0f-dx)*p01 + dx*p11); // 插值灰度
        Ix = (1.0f-dy)*(p10 - p00) + dy*(p11 - p01);                           // ∂v/∂x
        Iy = (1.0f-dx)*(p01 - p00) + dx*(p11 - p10);                           // ∂v/∂y
        return true;
    }
    void Edgedetector::pu(float Ixx,float Ixy,float Iyy,
                        float& lam1,float& lam2,float& dx,float& dy){

        const float theta = 0.5f * std::atan2(2.0*Ixy,Iyy-Ixx);
        const float c = std::cos(theta);
        const float s = std::sin(theta);

        const float d11 = Ixx * c *c - 2.0f*Ixy*c*s + Iyy * s*s;
        const float d22 = Ixx * s *s + 2.0f*Ixy*c*s + Iyy * c*c;

        lam1 = d22;//大特征值
        lam2 = d11;
        if(lam2<0.0f)lam2 = 0.0f;

        dx = s;//lamuda1的特征向量，Q的第二列
        dy = c;
    }

    void Edgedetector::Init(const Mat33f& K,float baseline_m){
        fx_ = K(0,0);fy_ = K(1,1);cx_ = K(0,2);cy_ = K(1,2);
        baseline_  = baseline_m;

        win_ = Config::Get<int>("win");
        lam1_min_ = Config::Get<int>("lamuda1");
        lam_ratio_ = Config::Get<float>("lamuda_ratio");
        angle_max_deg_ = Config::Get<float>("angle_max_deg_");
        min_height_ = Config::Get<int>("min_height");
        max_edges_ = Config::Get<int>("max_edges");
        car_width_ = Config::Get<float>("car_width");
        car_safe_ = Config::Get<float>("car_safe");
        cam_x_ = Config::Get<float>("cam_x");
        z_max_ = Config::Get<float>("z_max");
        min_area_ = Config::Get<int>("min_area");

        stereo_.Stereo_Init(K,K,Mat33f::Identity(),Vec3f(baseline_m*1000.0f,0.0f,0.0f));
        track_.Track_Init();

    }

    void Avoider::Init(){
        w_avoid_ = Config::Get<double>("w_avoid");
        v_avoid_ = Config::Get<double>("v_avoid");
        z_stop_ = Config::Get<float>("z_stop");
        clear_time_ = Config::Get<float>("clear_time");
    }

    

    void Edgedetector::StructM(const cv::Mat& img8,int sw,int sh,
                        std::vector<float>& Ixx,std::vector<float>& Ixy,std::vector<float>& Iyy){
        const int half = win_ / 2;
        const size_t N = (size_t)sw * sh;

        val_.assign(N,0.0f);
        gxf_.assign(N,0.0f);
        gyf_.assign(N,0.0f);
        //窗口遍历取值
        for(int v = 0 ; v < sh ; ++v){
            for(int u = 0;u < sw ; ++u){
                float val = 0.0f,gx = 0.0f,gy = 0.0f;
                if(!Bilinear8U(img8,2.0f*u+0.5f,2.0f*v+0.5f,val,gx,gy)) continue;
                const size_t i = (size_t)v*sw + u;
                val_[i] = val;
                gxf_[i] = gx;
                gyf_[i] = gy;
            }

        }
        //加权平均
        Ixx.assign(N,0.0f);
        Ixy.assign(N,0.0f);
        Iyy.assign(N,0.0f); 
        for(int v = half;v<sh-half;++v){
            for(int u = half;u<sw-half;++u){
                float sa = 0.0f,sb = 0.0f,sc = 0.0f;
                float sw_ = 0.0f;
                for(int dv = -half;dv <= half;++dv){
                    //行列索引压成一维
                    const size_t row = (size_t)(v+dv) * sw;
                    for(int du = -half;du <= half;++du){
                        const size_t i = row + (u+du);
                        const float wt = val_[i];//权重
                        if(wt <= 0.0f)continue;

                        const float gx = gxf_[i];
                        const float gy = gyf_[i];

                        sw_ += wt;
                        sa += wt*gx*gx;
                        sb += wt*gx*gy;
                        sc += wt*gy*gy;
                    }
                }
                if(sw_ < 1e-6f) continue;
                const size_t i = (size_t)v*sw + u;
                //归一化位0-1
                Ixx[i] = sa / sw_;
                Ixy[i] = sb / sw_;
                Iyy[i] = sc / sw_;
            }
        }

    }

    void Edgedetector::Label(const std::vector<uint8_t>& mask,int w,int h,std::vector<EdgeComp>& comps){
        comps.clear();
        label_.assign((size_t)w*h,0);
        //邻域偏移表,记录中心点周围8个方向,向右向下为正
        static const int dx8[8] = { 1,1,0,-1,-1,-1,0,1 };
        static const int dy8[8] = { 0,1,1,1,0,-1,-1,-1 };
        int id = 1;
        for(int v = 0;v<h;++v){
            for(int u = 0;u<w;++u){
                const size_t start = (size_t)v*w + u;
                if(!mask[start] || label_[start]) continue;//不是边缘且已经标记
                int x0 = w,y0 = h,x1 = -1,y1 = -1; // 外接框
                int area = 0;//点数
                double sumu = 0.0,sumv = 0.0;//质心累加
                stack_.clear();
                stack_.push_back((int)start);
                label_[start] = id;

                while(!stack_.empty()){
                    const int idx = stack_.back();
                    stack_.pop_back();
                    const int x = idx % w;//列数
                    const int y = idx / w;//行数
                    //累积质心
                    ++area;sumu += x;sumv += y;
                    //更新外接框
                    if(x<x0) x0=x;
                    if(x>x1) x1=x;
                    if(y<y0) y0=y;
                    if(y>y1) y1=y;

                    for(int k = 0;k<8;++k){
                        const int nx = x+dx8[k];
                        const int ny = y+dy8[k];
                        if(nx<0||nx>=w||ny<0||ny>=h)continue;
                        const size_t ni = (size_t)ny*w+nx;
                        //是边缘且没有标记就归为同一块
                        if(mask[ni] && !label_[ni]){
                            label_[ni] = id;
                            stack_.push_back((int)ni);
                        }
                    }
                }
                EdgeComp c;
                c.x0 = x0;c.y0 = y0;
                c.w = x1-x0+1;
                c.h = y1-y0+1;
                c.area = area;
                c.cx = float(sumu/area);
                c.cy = float(sumv/area);
                comps.push_back(c);
                ++id;
            }
        }
    }
    void Edgedetector::Detect(const cv::Mat& l,const cv::Mat& r){
        edges_.clear();
        has_ob_ = false;obs_x_ = 0.0f;obs_z_ = 0.0f;

        if(l.type() != CV_8UC1 || r.type() != CV_8UC1)return;
        const int W = l.cols;
        const int H = l.rows;
        const int sw = W/2;//2*2采样点列数，双线性插值是2*2的块
        const int sh = H/2;
        if(sw < 2*win_ || sh<2*win_) return;
        const size_t N = (size_t)sw*sh;

        StructM(l,sw,sh,jxx_,jxy_,jyy_);
        mask_.assign(N,0);
        const float tanmax = std::tan(angle_max_deg_*(float)M_PI/180.0f);

        for(int v = 1;v<sh-1;++v){
            for(int u = 1;u<sw-1;++u){
                const size_t i = (size_t)v*sw+u;
                const float a = jxx_[i];
                const float b = jxy_[i];
                const float d = jyy_[i];
                //梯度很小说明整个邻域都很平
                if(a+d < 2.0f*lam1_min_)continue;
                float lam1 = 0.0f,lam2 = 0.0f;
                float dx = 1.0f,dy = 0.0f;
                pu(a,b,d,lam1,lam2,dx,dy);
                if(lam1<lam1_min_)continue; 
                if(lam2>lam1/lam_ratio_) continue;//两个都大，角点
                if(std::fabs(dy)>tanmax*std::fabs(dx))continue;
                mask_[i] = 1;
            }
        }
        Label(mask_,sw,sh,comps_);

        if(comps_.empty())return;

        imgL32_.create(H,W,CV_32F);
        imgR32_.create(H,W,CV_32F);
        for(int y = 0;y<H;++y){
            const uchar* sl = l.ptr<uchar>(y);
            const uchar* sr = r.ptr<uchar>(y);
            float* dl = imgL32_.ptr<float>(y);
            float* dr = imgR32_.ptr<float>(y);
            for(int x = 0;x<W;++x){
                dl[x] = sl[x] * (1.0f/255.0f);
                dr[x] = sr[x] * (1.0f/255.0f);
            }
        }
        //每一条边做一次立体测距
        int n_comp = (int)comps_.size();
        int n_area = 0,n_h = 0,n_w = 0;
        int n_sad = 0,n_disp_low = 0,n_disp_up = 0;
        for(const EdgeComp& cp:comps_){
            if((int)edges_.size() >= max_edges_) break;   //限制每帧最多测几条
            if(cp.h < min_height_) {++n_h;continue;};              //太矮 不像竖边

            if(cp.area < min_area_) {++n_area;continue;}             //面积太小 噪声
            
            if(cp.w > max_width_)  {++n_w;continue;};              //太宽 不像一条线

            // 采样点坐标  原图坐标
            // 采样点 (cx,cy) 对应原图 (2·cx+0.5, 2·cy+0.5)
            const float uf = 2.0f*cp.cx + 0.5f;
            const float vf = 2.0f*cp.cy + 0.5f;
            const int ui = (int)std::lround(uf);
            const int vi = (int)std::lround(vf);

            cv::Point2i pl(ui, vi), pr;
            if(!stereo_.SAD(imgL32_, imgR32_, pl, pr)) { ++n_sad;continue;};  //越界或失败
           
            const float d_int = uf - float(pr.x);                 //整像素视差
            if(d_int <= 0.5f) { ++n_disp_low;continue;};      //没有视差/点在右图右侧
            if(d_int >= 127.0f){ 
                ++n_disp_up;

                LOGI << "[rej127] u="<<uf<<" v= "<<vf
                     << " pr.x="<<pr.x<<" area="<<cp.area
                     << " h= "<<cp.h<<" w=" << cp.w;

                continue;
            };    //最优落在搜索边界 认为没匹配上

            float disp = d_int;
            cv::Point2f d(-d_int, 0.0f);     //初值：沿极线往左 d_int
            //利用LK补偿亚像素精度
            if(track_.LK(imgL32_, imgR32_, cv::Point2f(uf, vf), d)){
                //视差仍为正（d.x < -0.5）、且纵向漂移不大
                if(d.x < -0.5f && std::fabs(d.y) <= 1.5f) disp = -d.x;
            }
            if(disp <= 0.5f) continue;

            //深度计算
            const float Z = fx_ * baseline_ / disp;
            const float X = (uf - cx_) * Z / fx_;
            const float Y = (vf - cy_) * Z / fy_;
            LOGI<< "点: "<< uf << "," << vf
                << "距离： Z = "<< Z <<" , X = "<<X
                << "面积筛: "<<n_area<<" 高度筛:"<<n_h<<" 宽度筛:"<<n_w
                << " 点在右侧:" <<n_disp_low<<" 点没匹配上"<<n_disp_up;

            trash_edges e;
            e.u = cp.cx; e.v = cp.cy;      // 采样点坐标（调试用）
            e.disp = disp;
            e.X = X; e.Y = Y; e.Z = Z;
            // 落在车身宽度走廊内（|X−偏移| < 半车宽+余量）且距离在有效范围
            e.in_path = (Z > z_min_) && (Z < z_max_) &&
                        (std::fabs(X - cam_x_) < 0.5f*car_width_ + car_safe_);
            edges_.push_back(e);

            //记录最近（Z 最小）的障碍
            if(e.in_path && (!has_ob_ || Z < obs_z_)){
                has_ob_ = true;
                obs_x_ = X;   //障碍横向位置（右正）
                obs_z_ = Z;   //障碍距离
            }
        }
        static int dpg = 0;
        if(++dpg % 30 == 0){
            int n = 0;
            for(auto m:mask_)n += m? 1:0;
            LOGI<<"避障轮次："<<n
                <<"边缘数目："<<comps_.size()
                <<"纵向障碍数目: "<<edges_.size()
                <<"是否是路径上的障碍"<<has_ob_
                <<"ob_x: " <<obs_x_<<" obs_z: " << obs_z_; 
        }
    }
    BaseCmd Avoider::Apply(const BaseCmd& ctrl,const Edgedetector& Ed,double now_s)
    {
        BaseCmd out = ctrl;                    // 默认原样返回正常指令
        if(ctrl.mode == 0) return out;         // 正常指令本来就是停车 → 不避

        //有障碍：第一次进入时选方向
        if(Ed.HasOb()){
            if(!avoiding_){
                avoiding_ = true;
                // 障碍在右（X≥0）→ 往左转（wz>0）；在左 → 往右转（wz<0）
                dir_ = (Ed.Obs_X() >= 0.0f) ? +1 : -1;
                t_start_ = now_s;
                LOGI << "避障开始: X=" << Ed.Obs_X() << " Z=" << Ed.Obs_Z()
                    << " 方向=" << (dir_ > 0 ? "左" : "右");
            }
            t_obs_ = now_s;                    //记录最近一次看到障碍的时刻
        }

        if(!avoiding_) return out;             //不在避让中正常指令

        // 连续 clear_time_ 都没看到障碍 → 结束避让，把控制交还给 Keep_direction
        // （它内部的 hold_direction / target_pw 没被动过，会自动拉回原航向/目标点）
        if(now_s - t_obs_ > clear_time_){
            avoiding_ = false;
            LOGI << "避障结束，用时 " << (now_s - t_start_) << " s";
            return out;
        }

        //仍在避让：覆盖转向，减速
        out.mode = 1;                          // 保持前进模式
        out.wz = dir_ * w_avoid_;              // 朝避让方向转
        out.vx = (Ed.HasOb() && Ed.Obs_Z() < z_stop_)
                ? 0.0f                        // 太近 → 只原地转，不再往前
                : std::min(ctrl.vx, v_avoid_);// 否则限速慢行
        return out;
    }
}