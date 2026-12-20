#include "undistored.hpp"

namespace YM_SLAM{

    void UD::UD_Init(){
        D1 = Config::GetEigen<Vec5>("D1");
        D2 = Config::GetEigen<Vec5>("D2");
        k11 = D1(0);k12 = D1(1);
        k21 = D2(0);k22 = D2(1);
        K1 = Config::GetEigen<Mat33f>("K1");
        K2 = Config::GetEigen<Mat33f>("K2");
        fx_1 = K1(0,0); fy_1 = K1(1,1); cx_1 = K1(0,2); cy_1 = K1(1,2);
        fx_2 = K2(0,0); fy_2 = K2(1,1); cx_2 = K2(0,2); cy_2 = K2(1,2);
    }
    //使用前需要初始化摄像头
    void UD::Build_map(int height,int width){
        map1.create(height,width,CV_32FC2);
        map2.create(height,width,CV_32FC2);
        for(int j = 0;j < height;j++){
            for(int i = 0;i < width; i++){
                Vec3f camera_pt1 = Tool::uv_2_camera(i,j,1);
                Vec3f camera_pt2 = Tool::uv_2_camera(i,j,2);

                cv::Point2f pt1,pt2;
                Undistored(camera_pt1[0],camera_pt1[1],1,pt1);
                Undistored(camera_pt2[0],camera_pt2[1],2,pt2);
                cv::Point2f pt1_uv = Tool::camera_2_uv(pt1,1);
                cv::Point2f pt2_uv = Tool::camera_2_uv(pt2,2);
                map1.at<cv::Vec2f>(j,i) = cv::Vec2f(pt1_uv.x,pt1_uv.y);
                map2.at<cv::Vec2f>(j,i) = cv::Vec2f(pt2_uv.x,pt2_uv.y); 
                
            }
        }
    }
    void UD::Remap(cv::Mat& src,cv::Mat& dst,int id){
        const cv::Mat& map = (id == 1) ? map1 : map2;
        dst.create(src.size(), CV_8UC3);

        for(int v = 0; v < dst.rows; ++v){
            const cv::Vec2f* m = map.ptr<cv::Vec2f>(v);
            float* d       = dst.ptr<float>(v);
            for(int u = 0; u < dst.cols; ++u){
                Bilinear_Interpolation(src, m[u][0], m[u][1], d[u]);   
            }
        }
    }

    bool UD::Bilinear_Interpolation(cv::Mat& img,float x,float y,float& output){
        w = img.cols;
        h = img.rows;
        float x0 = floor(x);
        float y0 = floor(y);

        if(x0 < 0 || y0 < 0 || x0 >= w-1 || y0 >=h-1){
            output = 0.0f;
            return false;
        }

        float dx = x - x0;
        float dy = y - y0;

        float Q11,Q12,Q21,Q22;

        Q11 = img.at<float>(y0,x0);
        Q12 = img.at<float>(y0+1,x0);
        Q21 = img.at<float>(y0,x0+1);
        Q22 = img.at<float>(y0+1,x0+1);

        float top = Q11 * (1-dx) + Q21 * dx;
        float bot = Q12 * (1.0 - dx) + Q22 * dx;

        output =  top * (1.0 - dy) + bot * dy;
        return true;
    }

    void UD::Undistored(float x,float y,int id,cv::Point2f& output){

        if(id == 1){
            float r2 = x*x + y*y;
            float radial = 1.0 + k11*r2 + k12*r2*r2;
            output.x = x*radial;
            output.y = y*radial;
        }
        if(id == 2){
            float r2 = x*x + y*y;
            float radial = 1.0 + k21*r2 + k22*r2*r2;
            output.x = x*radial;
            output.y = y*radial;
        }
    }
    
    

}