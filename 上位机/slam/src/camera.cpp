#include "camera.hpp"

namespace YM_SLAM{
    void Camera::Camera_Init(){
        camera1_id = Config::Get<int>("camera1_id");
        camera2_id = Config::Get<int>("camera2_id");
        width = Config::Get<int>("width");
        height = Config::Get<int>("height");
        cap1.set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc('M', 'J', 'P', 'G')); 
        cap1.open(camera1_id,cv::CAP_V4L2);
        cap1.set(cv::CAP_PROP_FRAME_WIDTH, width);
        cap1.set(cv::CAP_PROP_FRAME_HEIGHT, height);
        cap2.set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'));
        cap2.open(camera2_id,cv::CAP_V4L2);
        cap2.set(cv::CAP_PROP_FRAME_WIDTH, width);
        cap2.set(cv::CAP_PROP_FRAME_HEIGHT, height);
         

        if(!cap1.isOpened()) LOGE << "camera1 error";
        if(!cap2.isOpened()) LOGE << "camera2 error";
    }
    void Camera::Show_camera(){
        cap1 >> frame1;
        cap2 >> frame2;
        if(frame1.empty() || frame2.empty()){
            LOGE << "empty frame";
            return;
        } 
        cv::imshow("Camera1",frame1);
        cv::imshow("Camera2",frame2);

    }
    void Camera::Write_down(std::string file_path1,std::string file_path2){
        cv::Mat frame1_gray,frame2_gray;
        cv::cvtColor(frame1,frame1_gray,cv::COLOR_BGR2GRAY);
        cv::cvtColor(frame2,frame2_gray,cv::COLOR_BGR2GRAY);
        
        bool ok1 = cv::imwrite(file_path1,frame1_gray);
        bool ok2 = cv::imwrite(file_path2,frame2_gray);
        if(ok1 && ok2){
            LOGI<<"already write down";
        }else{
            LOGE<<"write down fail";
        }
        
    }
    bool Camera::Grab_steamer(cv::Mat& l,cv::Mat& r,double& t){
        if(!cap1.grab() || !cap2.grab()) return false;
        //先抓取再解码
        cap1.retrieve(l);
        cap2.retrieve(r);
        if(l.empty() || r.empty()) return false;

        double t1 = cap1.get(cv::CAP_PROP_POS_MSEC);
        double t2 = cap2.get(cv::CAP_PROP_POS_MSEC);
        t = 0.5 * (t1 + t2);

        // 两台 USB 相机没有硬件同步，POS_MSEC 的计时基准各自独立，
        // 差值恒定偏大是正常的。这里只统计告警，绝不丢帧
        // （之前 >10ms 就 return false，导致一帧都取不到，窗口全黑）
        static double skew_sum = 0.0;
        static long   skew_cnt = 0;
        static auto t_last = std::chrono::steady_clock::now();
        skew_sum += std::fabs(t1 - t2);
        
        if (++skew_cnt % 120 == 0) {
            const auto now = std::chrono::steady_clock::now();
            const double sec = std::chrono::duration<double>(now-t_last).count();
            t_last = now;
            LOGI << "采集帧率" << (sec > 1e-6 ? 120.0 / sec : 0.0) << "fps"
                 << "分辨率"  <<  l.cols << "x" << l.rows
                 << "左右母时间戳偏差均值"  << std::fabs(skew_sum/skew_cnt) << "ms";
        }

        for(int k = 0;k<3;++k){
            if(std::fabs(t1-t2) <= 25) break;//25ms对齐
            if(t1 < t2){
                if(cap1.grab())
                t1 = cap1.get(cv::CAP_PROP_POS_MSEC);
            }else{
                if(cap2.grab())
                t2 = cap2.get(cv::CAP_PROP_POS_MSEC);
            }
        }
        cap1.retrieve(l);cap2.retrieve(r);
        t = 0.5 *(t1+t2);
        LOGI << "对齐后偏差 " << std::fabs(t1-t2) << " ms";
        return true;
    }

}