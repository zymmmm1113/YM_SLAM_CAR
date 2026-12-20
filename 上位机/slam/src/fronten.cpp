#include <chrono>
#include <opencv4/opencv2/opencv.hpp>
#include <opencv4/opencv2/highgui.hpp>
#include "fronten.hpp"

namespace YM_SLAM{
    void Fronten::Init(){
        rect_.Stereo_Rect_Init(K_new,baseline);
        rect_.Build_map();
        tool_.Tool_Init(K_new,K_new);
        stereo_.Stereo_Init(K_new,K_new,Mat33f::Identity(),Vec3f(baseline,0.0f,0.0f));

        track_.Track_Init();
        Mat33 Kd = K_new.cast<double>();
        imporve_.Imporve_T_init(Kd);

        max_cnt = Config::Get<int>("max_cnt");
        if(max_cnt <= 0) max_cnt = 150;
        min_dist = Config::Get<float>("min_dist");
        if(min_dist <= 0.0f) min_dist = 20.0f;
        life_ = Config::Get<int>("life");
        if(life_ <= 0) life_ = 25;
        n_new_ = std::max(1,max_cnt/life_);

        max_depth_ = Config::Get<float>("max_depth");
        if(max_depth_ <= 0.0f) max_depth_ = 30.0f;
        max_error_ = Config::Get<float>("max_error");
        if(max_error_ <= 0.0f) max_error_ = 4.0f;

        fx = K_new(0,0);  fy = K_new(1,1);
        cx = K_new(0,2);  cy = K_new(1,2);

        LOGI << "fronten: max_cnt=" << max_cnt
                  << " min_dist=" << min_dist
                  << " life=" << life_ << " n_new=" << n_new_
                  << " max_depth=" << max_depth_
                  << " max_error=" << max_error_
                  << " fx=" << fx << " cx=" << cx;

        percent_kf = Config::Get<float>("percent_kf");
        kf_min_t = Config::Get<float>("kf_min_t");
        kf_min_r = Config::Get<float>("kf_min_r");
        kf_max = Config::Get<int>("kf_max");
        Window = Config::Get<int>("Window");

        backend_.Backend_Init(fx,fy,cx,cy,baseline);
        //后端 启动！！！！！！！！！！！！！！！！！！！！
        ba_therad_ = std::thread(&Fronten::BackendLoop,this);
    }
    //===========================================
    //后端
    //===========================================
    void Fronten::Stop(){
        ba_quit_ = true;
        ba_cv_.notify_all();
        //join:等待线程结束并清理资源
        //joinable:返回线程是否可以执行join
        if(ba_therad_.joinable())ba_therad_.join();
    }
    void Fronten::RequestBA(int kf_begin,int kf_end){
        //在构造g时立即锁定mappoint，在g离开作用域立刻解所
        std::lock_guard<std::mutex> g(map_mutex_);
        ba_kf_begin_ = kf_begin;
        ba_kf_end_ = kf_end;
        ba_request_ = true;
        ba_cv_.notify_one();//唤醒一个等待的线程，上锁之后开始运行
    }
    void Fronten::BackendLoop(){
        IO::SetThreadName("ba");
        while(!ba_quit_){
            int kf_begin = 0,kf_end = 0;

            //等请求
            {
                std::unique_lock<std::mutex> lk(map_mutex_);
                //while(!(ba_quit_.load() || ba_request_)) wait(lk)
                //ba_quit_.load() || ba_request_ = false,释放锁,进入condition_variable队列休眠等待notify唤醒
                //ba_quit_.load() || ba_request_ = true,；带锁直接进入下一步
                ba_cv_.wait(lk,[&]{return ba_quit_.load() || ba_request_.load();});
                if(ba_quit_) break; //退出线程

                ba_request_ = false;
                kf_begin = ba_kf_begin_;
                kf_end = ba_kf_end_;
            }
            ba_busy_ = 1;

            //深拷贝
            std::map<int,FramePtr> kf_temp;//关键帧副本
            std::map<int,MapPointPtr> mp_temp;//地图点副本
            {
                std::lock_guard<std::mutex> g(map_mutex_);

                for(int k = kf_begin;k<=kf_end;++k){
                    auto it = keyframes_.find(k);
                    if(it == keyframes_.end()) continue;

                    auto copy = std::make_shared<Frame>(*it -> second);
                    copy -> feats.clear();
                    copy -> img_l.release();
                    copy -> img_r.release();
                    kf_temp[k] = copy;
                }

                for(auto& kv : mappoints_){
                    auto& mp = kv.second;
                    if(!mp || mp->bad) continue;

                    bool in_window = false;
                    for(auto& ob : mp->obs_l){
                        if(ob.first >= kf_begin && ob.first <= kf_end){
                            in_window = true;
                            break;
                        }
                        
                    }
                    if(!in_window)continue;
                    mp_temp[kv.first] = std::make_shared<MapPoint>(*mp);
                }
                {
                    int n_ge2 = 0, n_eq1 = 0;
                    for(auto& kv : mp_temp){
                        int n = 0;
                        for(auto& ob : kv.second->obs_l)
                            if(ob.first >= kf_begin && ob.first <= kf_end) ++n;
                        if(n >= 2) ++n_ge2; else ++n_eq1;
                    }
                    LOGI << "BA 采样窗口[" << kf_begin << "," << kf_end
                            << "] 参与优化的关键帧个数=" << kf_temp.size()
                            << " 参与优化的地图点个数=" << mp_temp.size()
                            << " 观测大于>=2:" << n_ge2
                            << " 观测==1:" << n_eq1;
                }
            }
            if(kf_temp.size()<2||mp_temp.size()<10){
                    ba_busy_ = 0;
                    continue;
                }
            const bool ok = backend_.Local_PoseBA(kf_temp,mp_temp,kf_begin,kf_end);
            
            //写回
            if(ok){
                std::lock_guard<std::mutex> g(map_mutex_);

                //位姿写回
                for(auto& kv : kf_temp){
                    auto it = keyframes_.find(kv.first);
                    it->second->R    = kv.second->R;
                    it->second->t_cw = kv.second->t_cw;
                }

                //点写回
                for(auto& kv : mp_temp){
                    auto it = mappoints_.find(kv.first);
                    if(it->second->bad) continue;
                    it->second->Pw = kv.second->Pw;
                }
                

                LOGI << "BA 完成 window[" << kf_begin << "," << kf_end << "]"
                        << " 参与优化的关键帧个数=" << kf_temp.size() - 1
                        << " 参与优化的地图点个数=" << mp_temp.size()
                        << " cost=" << backend_.last_cost();
            }else{
                LOGW << "BA failed, window[" << kf_begin << "," << kf_end << "]";
            }

            ba_busy_ = 0;
        }
    }

    //============================================
    //前端
    //============================================

    void Fronten::Rectify(const cv::Mat& L,const cv::Mat& R){
        // L/R 各自独立处理，绝不能用一路的结果去覆盖另一路
        cv::Mat gray_l, gray_r;
        if      (L.channels() == 3) cv::cvtColor(L, gray_l, cv::COLOR_BGR2GRAY);
        else if (L.channels() == 4) cv::cvtColor(L, gray_l, cv::COLOR_BGRA2GRAY);
        else                        gray_l = L;

        if      (R.channels() == 3) cv::cvtColor(R, gray_r, cv::COLOR_BGR2GRAY);
        else if (R.channels() == 4) cv::cvtColor(R, gray_r, cv::COLOR_BGRA2GRAY);
        else                        gray_r = R;

        rect_.Remap_Fast(gray_l,imgl8_,1,1);
        rect_.Remap_Fast(gray_r,imgr8_,2,1);

        // GFTTDetector 内部是 `if (type != CV_8U) cvtColor(BGR2GRAY)`，
        // 喂 CV_32F 单通道会直接抛 Bad number of channels，
        // 所以 8U 保留一份给提点，32F 归一化一份给 LK / SAD
        imgl8_.convertTo(imgl_,CV_32F,1.0/255.0);
        imgr8_.convertTo(imgr_,CV_32F,1.0/255.0);

        static int dbg = 0;
        /*
        if (dbg++ < 3) {
            const cv::Scalar m8 = cv::mean(imgl8_);
            
            LOGI << "校正: 左(ch=" << L.channels() << ")  右(ch=" << R.channels()
                      << ")  -> imgl8_(ch=" << imgl8_.channels() << " type=" << imgl8_.type()
                      << " " << imgl8_.cols << "x" << imgl8_.rows
                      << ")  imgl_(type=" << imgl_.type() << ")"
                      << "  mean=" << m8[0]
                      << "  rawL_mean_0=" << cv::mean(gray_l)[0];
            
        }
        */
    }

    void Fronten::DetectNew(){
        // 首帧提满，之后每帧固定补 n_new_ 个（配合 birth 打散，数量自然稳定在 max_cnt 附近）
        const bool first = feats_.empty();
        int budget = first ? max_cnt : n_new_;
        // 点掉太多（快速运动/遮挡）时多补一些
        const int deficit = max_cnt - (int)feats_.size();
        if (!first && deficit > budget) budget = std::min(deficit, budget * 3);
        if (budget <= 0) return;

        cv::Mat mask(imgl_.size(),CV_8UC1,cv::Scalar(255));
        //已有特帧标黑避免重复提点
        for(const auto& f : feats_)
            cv::circle(mask,f.uv,(int)min_dist,cv::Scalar(0),-1);

        cv::Ptr<cv::GFTTDetector> gftt = cv::GFTTDetector::create(
            budget * 4,       //最大特征点数
            0.01,             //质量等级
            min_dist,         //特征点间隔
            3,                //块大小
            false,            //用Harris不,false = shi-Tomasi
            0.04              //k
        );
        //4*4网格
        const int gx = 4,gy = 4,nc = gx*gy;
        //步长确保铺满全图
        const int cw = imgl_.cols / gx;
        const int ch = imgl_.rows / gy;
        const int per_cell = std::max(1, budget / nc);
        // 轮转起点：每帧从不同格子开始，避免长期只补左上角
        const int start = (int)(frame_id_ % nc);

        int added = 0;
        for(int k = 0;k<nc && added < budget;++k){
            const int idx = (start + k) % nc;
            const int r = idx / gx, c = idx % gx;

            const cv::Rect roi(c*cw,r*ch,cw,ch);

            std::vector<cv::KeyPoint> kps;
            //mask中一右特帧点会标黑，间距至少为min_dist,检测器会忽略掉黑色的点，只对非零像素进行检测
            //检测器会把像素值=0的地方的响应值设置为0
            gftt -> detect(imgl8_(roi),kps,mask(roi));

            for(int i=0;i<(int)kps.size() && i<per_cell && added<budget;++i){
                    const cv::Point2f uv = kps[i].pt + cv::Point2f((float)roi.x,(float)roi.y);
                    //离边界太近的点，LK 窗口一定会越界，直接不要
                    const int margin = std::max((int)min_dist, 16);
                    if (uv.x < margin || uv.y < margin ||
                        uv.x > imgl_.cols - margin || uv.y > imgl_.rows - margin) continue;

                    Feature f;
                    f.id = next_id ++;
                    f.uv = uv;
                    // ★ 首帧把出生帧号打散到 [frame_id_-life_, frame_id_]，
                    //   否则 150 个点会在同一帧集体退休 -> 位姿永久丢失
                    f.birth = first ? (frame_id_ - (int)(next_id % life_)) : frame_id_;
                    feats_.push_back(f);
                    cv::circle(mask,f.uv,(int)min_dist,cv::Scalar(0),-1);
                    ++added;
            }
        }
    }
    //同一台相机，输出相机速度
    void Fronten::LK_Track(){
        std::vector<Feature> keep;
        keep.reserve(feats_.size());

        int n_lk_fail = 0, n_bound = 0, n_old = 0;

        for(auto& f:feats_){
            //丢弃旧帧
            if(frame_id_ - f.birth > life_) { ++n_old; continue; }
            //恒速模型
            cv::Point2f d = f.vel;
            if(!track_.LK(pre_l,imgl_,f.uv,d)){ ++n_lk_fail; continue; }

            const cv::Point2f uv_new = f.uv + d;
            //边界检测
            if(uv_new.x < min_dist || uv_new.y < min_dist ||
                uv_new.x > imgl_.cols - min_dist ||
                uv_new.y > imgl_.rows - min_dist) { ++n_bound; continue; }

            f.vel = d;
            f.uv  = uv_new;
            f.track_cnt++;
            f.depth = -1.0f;//重新算视差
            //如果该特帧点既是地图点也是特帧点，success++
            if(f.mp){
                f.mp -> success++;
                f.mp -> last_frame = frame_id_;
            }
            keep.push_back(f);

        }
        feats_.swap(keep);

        static int dbg4 = 0;
        if (dbg4++ < 5)
            LOGI << "LK: 最终总量=" << (n_lk_fail + n_bound + (int)keep.size() + n_old)
                      << " 追踪成功=" << keep.size()
                      << " 追踪失败=" << n_lk_fail
                      << " 边缘点=" << n_bound
                      << " 旧点=" << n_old
                      << " pre_l=" << pre_l.cols << "x" << pre_l.rows
                      << " cur=" << imgl_.cols << "x" << imgl_.rows;
    }
    //同一时刻获取视差
    void Fronten::TrackStereo(){
        
        const float bm = baseline * 0.001f; //mm->m
        int n_ok = 0, n_sad_fail = 0, n_nodisp = 0, n_lkfail = 0, n_jump = 0;
        int n_negdx = 0,n_dy = 0;//边界的失败点
        for(auto& f:feats_){
            //沿用上一帧视差
            float d0 = (f.disp_prev > 0.0f) ? f.disp_prev : 0.0f;
            //新点
            if(d0 >= 0.5f && f.uv.x < d0+Window/2 + 2){f.depth = -1.0f; ++n_negdx; continue;}
            if(d0 <= 0.0f){
                cv::Point2i pr;
                const cv::Point2i pl(cvRound(f.uv.x),cvRound(f.uv.y));
                if(!stereo_.SAD(imgl_,imgr_,pl,pr)){f.depth = -1; ++n_sad_fail; continue;}

                d0 = f.uv.x - pr.x;  //x方向视差
                if(d0 <= 0.5f){f.depth = -1.0f; ++n_nodisp; continue;}
            }
            //补偿亚像素精度，右相机需要将视差设为负，因为左相机的成像点在右相机靠左位置
            //ul-(ul-ur)
            cv::Point2f d(-d0,0.0f);
            //在右图寻找左图的对应点
            if(!track_.LK(imgl_,imgr_,f.uv,d)){f.depth = -1.0f; ++n_lkfail; continue;}
            //如果dx过大，代表左相机的目标点相比右相机在右边，这不符合实际
            if(d.x > -0.5f){f.depth = -1.0f; ++n_negdx; continue;}//补偿亚像素精度，如果dx过大，代表左相机的目标点相比右相机在右边，这不符合实际
            if(std::abs(d.y) > 1.5f){f.depth = -1.0f; ++n_dy; continue;}

            const float disp = -d.x;
            f.uv_r = f.uv + d;
            f.disp_prev = disp;
            f.depth = float(fx*bm/disp);
            ++n_ok;
        }

        static int dbg5 = 0;
        if (dbg5++ < 50)
            LOGI << "Stereo: ok=" << n_ok << "/" << feats_.size()
                      << " SAD匹配失败=" << n_sad_fail
                      << " 获取不到深度="  << n_nodisp
                      << " 光流失败="  << n_lkfail
                      << " dx过大=" << n_negdx
                      << " 未在水平线=" << n_dy;
    }
    //前端位姿迭代
    bool Fronten::Estimate_T(){
        std::vector<Vec3f> Pw;
        std::vector<cv::Point2f> uv;
        Pw.reserve(feats_.size());
        uv.reserve(feats_.size());

        int n_mp = 0, n_obs = 0, n_nan = 0;
        {
            std::lock_guard<std::mutex> g(map_mutex_);
            for(const auto& f:feats_){
                const auto& mp = f.mp;
                if(!mp || mp->bad) continue;
                ++n_mp;
                if(mp->success < 2) continue; //至少观测两帧
                ++n_obs;
                if(!mp->Pw.allFinite()){ ++n_nan; continue; }
                if(!std::isfinite(f.uv.x) || !std::isfinite(f.uv.y)){ ++n_nan; continue; }
                Pw.push_back(mp->Pw.cast<float>());
                uv.push_back(f.uv);
            }
        }
        static int dbg6 = 0;
        if (dbg6++ < 6)
            LOGI << "Estimate: feats=" << feats_.size()
                      << " has_mp=" << n_mp << " obs>=2=" << n_obs
                      << " nan=" << n_nan << " used=" << Pw.size();

        (void)n_mp; (void)n_obs; (void)n_nan;
        if(Pw.size() < 6)return false;

        Mat33 R = R_cw_;
        Vec3 t = t_cw_;
        Vec6 se3;
        bool ok = false;

        // 相机每帧的运动量检查，防止 GN/DLT 把位姿带飞
        auto sane = [&](const Mat33& Rn, const Vec3& tn, const char* tag) -> bool {
            if(!Rn.allFinite() || !tn.allFinite()) return false;
            if(!has_pnp) return true;
            const double dtrans = (tn - t_cw_).norm();
            const double dang   = Rotation::Angle(Rn, R_cw_);   
            if(dtrans > 0.5 || dang > 0.9){
                static int dbgc = 0;
                if(dbgc++ < 10)
                    LOGW << tag << " jump rejected: dt=" << dtrans
                                 << "m  dR=" << dang << "rad";
                return false;
            }
            return true;
        };

        // 1) 连续帧优先用上一帧位姿做 GN：DLT 对噪声敏感，初值反而不如上一帧
        if(has_pnp){
            Mat33 Rg = R;  Vec3 tg = t;
            if(imporve_.Jacobi_imporve(Pw,uv,Rg,tg,se3) && sane(Rg,tg,"GN")){
                R = Rg;  t = tg;  ok = true;
            }
        }

        // 2) 首帧或 GN 失败：退回 DLT 初始化 + GN
        if(!ok){
            Mat33 Rd = R;  Vec3 td = t;
            if(!imporve_.PnP(Pw,uv,Rd,td)){ LOGW << "PnP failed";  return false; }
            if(!imporve_.Jacobi_imporve(Pw,uv,Rd,td,se3)){ LOGW << "GN failed"; return false; }
            if(!sane(Rd,td,"DLT")) return false;
            R = Rd;  t = td;  ok = true;
        }

        //绝不把 NaN 写回位姿，否则下一帧建出来的地图点全是坏的
        if(!R.allFinite() || !t.allFinite()){
            LOGE << "pose NaN, 丢掉";
            return false;
        }

        R_cw_  =  R;
        t_cw_  =  t;
        has_pnp = true;

        static int log_pose_cnt = 0;
        if (++log_pose_cnt % 30 == 1) {
            LOGI << "pose ok, i内点=" << Pw.size()
                 << " t_cw= " << t.transpose();
        }
        return true;
    }
    void Fronten::getNewMappoint(){
        
        const Mat33  Rt = R_cw_.transpose();
        int made = 0;

        for(auto& f:feats_){
            if(f.mp) continue;//已设置地图点跳过
            if(!std::isfinite(f.depth)) continue;                   
            if(f.depth <= 0.1f || f.depth > max_depth_) continue;
            auto mp = std::make_shared<MapPoint>();
            mp->id = next_mp_id_ ++;
            mp->z0 = f.depth;
            const Vec3 Pc((f.uv.x-cx)/fx*f.depth,
                          (f.uv.y-cy)/fy*f.depth,
                            f.depth);
            mp -> Pw = Rt * (Pc - t_cw_);
            mp -> success = 1;
            mp -> last_frame = frame_id_;

            if(!mp->Pw.allFinite()) continue;                       //建出坏点就不挂上去

            {
                std::lock_guard<std::mutex> g(map_mutex_);
                f.mp = mp;
                mappoints_[mp->id] = mp;
            }

            ++made;
        }

        static int dbg7 = 0;
        if (dbg7++ < 6)
            LOGI << "Forge: made=" << made << " of " << feats_.size();
        (void)made;
    }
    void Fronten::examin_error(){
        for(auto&f:feats_){
            const auto& mp = f.mp;
            if(!mp || mp -> bad) continue;
            {
                std::lock_guard<std::mutex> g(map_mutex_);//Pw
                const Vec3 Pc = R_cw_ * mp -> Pw + t_cw_;
            
                if(Pc.z() < 0.1f){
                    mp -> bad = true;
                    f.mp.reset();   
                    f.depth = -1.0f;
                    continue;
                }
            
                const float u = float(fx * Pc.x() / Pc.z() + cx);
                const float v = float(fy * Pc.y() / Pc.z() + cy);
                const float dx = u - f.uv.x, dy = v - f.uv.y;
                const float e  = std::sqrt(dx*dx + dy*dy);

                mp->err_avg = 0.8f * mp->err_avg + 0.2f * e;
                if(e > max_error_) ++mp->bad_cnt;
                else               mp->bad_cnt = std::max(0, mp->bad_cnt - 1);
                //连续 20 帧超差才去掉
                if(mp->bad_cnt >= 10) {mp->bad = true;f.mp.reset();f.depth = -1.0f;}  
            }         
        }
    }
    bool Fronten::NeedNewKeyFrame()const{
        if(keyframes_.empty()) return true;

        const Frame& last = *keyframes_.rbegin()->second;//取最新的（也就是最后一个）keyframesmap的值
        if((int)feats_.size() < (int)(max_cnt * percent_kf)) return true;//追踪点过少就立刻插入
        //相对于上一个关键帧的平移和旋转
        const double dt = (t_cw_ - last.t_cw).norm();
        const double dr = Rotation::Angle(R_cw_,last.R);
        if(dt > kf_min_t || dr > kf_min_r) return true;
        


        return(frame_id_ - last_kf_id) >= kf_max;
    }
    void Fronten::InsertKeyFrame(){
        std::lock_guard<std::mutex> g(map_mutex_);

        ++next_kf_id;
        frame_.id = next_kf_id;
        frame_.is_keyframe = true;

        frame_.feats = feats_;
        for(auto& f:frame_.feats){
            if(!f.mp || f.mp->bad) continue;
            f.mp->obs_l[next_kf_id] = f.uv;
            if(f.uv_r.x > 0.0f)f.mp->obs_r[next_kf_id] = f.uv_r;
        }
        keyframes_[next_kf_id] = std::make_shared<Frame>(frame_);
        last_keyframe_id_ = next_kf_id;
        last_kf_id = frame_id_;
    }


    bool Fronten::Process(double t,const cv::Mat& L,const cv::Mat& R){
        if(L.empty() || R.empty()) return false;
        using clk = std::chrono::steady_clock;
        auto tick = [](clk::time_point a){
            return std::chrono::duration<double,std::milli>(clk::now()-a).count();
        };

        //1.校正
        ++frame_id_;
        auto t0 = clk::now();
        Rectify(L,R);
        const double dt_rect = tick(t0);

        double dt_lk = 0, dt_det = 0, dt_stereo = 0, dt_pnp = 0;
        bool pose_ok = false;

        if(pre_l.empty()){
            R_cw_ = Mat33::Identity();
            t_cw_ = Vec3::Zero();

            auto a = clk::now(); DetectNew();     dt_det    = tick(a);
            a      = clk::now(); TrackStereo();   dt_stereo = tick(a);
            getNewMappoint();
            pose_ok = true;
        }else{
            auto a = clk::now(); LK_Track();      dt_lk     = tick(a);
            a      = clk::now(); DetectNew();     dt_det    = tick(a);
            a      = clk::now(); TrackStereo();   dt_stereo = tick(a);
            a      = clk::now(); pose_ok = Estimate_T();   dt_pnp = tick(a);

            // ★ 无论位姿成败都要给新点建档，否则会出现“没有地图点 -> PnP 失败
            //   -> 不建点 -> 永远没有地图点”的死锁。建点用的是最近一次可信位姿，
            //   误差最多一帧运动量，靠 success>=2 这道门槛拦在 PnP 之外。
            getNewMappoint();

            if(pose_ok){
                examin_error();//只在新位姿可信时剔除差观测
            }
            
            
        }
        
        static int dbg3 = 0;
        
        if (dbg3++ % 30 == 0) {
            LOGI << "timing f" << frame_id_ << " feats=" << feats_.size()
                      << " rect=" << dt_rect << "ms"
                      << " lk="   << dt_lk   << "ms"
                      << " det="  << dt_det  << "ms"
                      << " stereo=" << dt_stereo << "ms"
                      << " pnp="  << dt_pnp  << "ms"
                      << " pose=" << (pose_ok ? "ok" : "LOST");
        }
        
        frame_.t = t;
        frame_.img_l = imgl_;
        frame_.img_r = imgr_;
        frame_.feats = feats_;
        frame_.R = R_cw_;
        frame_.t_cw = t_cw_;
        frame_.is_keyframe = false;
        if(pre_l.empty()||pose_ok){
            if(NeedNewKeyFrame()){
                InsertKeyFrame();
                frame_.is_keyframe = true;

                if(next_kf_id >= 3 && (next_kf_id % 2 == 0 )){
                    const int kf_end = next_kf_id;
                    const int kf_begin = std::max(1,kf_end - 9);
                    //上一轮BA没有跑完就跳过这一次
                    if(ba_busy_.load() == 0){
                        RequestBA(kf_begin,kf_end);
                    }
                }
            }
        }

         
        pre_l = imgl_.clone();
        return pose_ok;
    }

}