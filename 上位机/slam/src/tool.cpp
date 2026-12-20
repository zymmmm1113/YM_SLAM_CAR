#include "tool.hpp"

namespace YM_SLAM{
    float Tool::fx_1 = 0, Tool::fy_1 = 0, Tool::cx_1 = 0, Tool::cy_1 = 0;
    float Tool::fx_2 = 0, Tool::fy_2 = 0, Tool::cx_2 = 0, Tool::cy_2 = 0;
    Mat33f Tool::K1, Tool::K2;

    void Tool::Tool_Init(){
        K1 = Config::GetEigen<Mat33f>("K1");
        K2 = Config::GetEigen<Mat33f>("K2");
        fx_1 = K1(0,0); fy_1 = K1(1,1); cx_1 = K1(0,2); cy_1 = K1(1,2);
        fx_2 = K2(0,0); fy_2 = K2(1,1); cx_2 = K2(0,2); cy_2 = K2(1,2);
    }
    void Tool::Tool_Init(Mat33f K1_,Mat33f K2_){
        K1 = K1_;
        K2 = K2_;
        fx_1 = K1(0,0); fy_1 = K1(1,1); cx_1 = K1(0,2); cy_1 = K1(1,2);
        fx_2 = K2(0,0); fy_2 = K2(1,1); cx_2 = K2(0,2); cy_2 = K2(1,2);
    }
    Vec3 Tool::world_2_uv(Vec3 camera_pt,int id){
        float fx = (id == 2) ? fx_2 : fx_1;
        float fy = (id == 2) ? fy_2 : fy_1;
        float cx = (id == 2) ? cx_2 : cx_1;
        float cy = (id == 2) ? cy_2 : cy_1;

        camera_pt = camera_pt / camera_pt[2];
        Vec3 uv_pt;
        uv_pt(0) = camera_pt(0) * fx + cx;
        uv_pt(1) = camera_pt(1) * fy + cy;
        uv_pt(2) = 1;
        return uv_pt;
    }
    Vec3f Tool::uv_2_camera(int x,int y,int id){
        float fx = (id == 2) ? fx_2 : fx_1;
        float fy = (id == 2) ? fy_2 : fy_1;
        float cx = (id == 2) ? cx_2 : cx_1;
        float cy = (id == 2) ? cy_2 : cy_1;

        Vec3f camera_pt;
        camera_pt(0) = (x - cx) / fx;
        camera_pt(1) = (y - cy) / fy;
        camera_pt(2) = 1;
        return camera_pt;
    }
    cv::Point2f Tool::camera_2_uv(cv::Point2f camera_pt,int id){
        float fx = (id == 2) ? fx_2 : fx_1;
        float fy = (id == 2) ? fy_2 : fy_1;
        float cx = (id == 2) ? cx_2 : cx_1;
        float cy = (id == 2) ? cy_2 : cy_1;

        cv::Point2f pt;
        pt.x = camera_pt.x * fx + cx;
        pt.y = camera_pt.y * fy + cy;
        return pt;
    }
    
    
}