#include "include/undistored.hpp"
#include "include/camera.hpp"
#include "include/tool.hpp"
using namespace YM_SLAM;
//去畸变
int main(){
    IO::Instance().Init("log", "take_photo_underundistored", LogLevel::Info, true, true);
    // 依次尝试几个常见工作目录下的 config.yaml
    bool cfg_ok = false;
    if(Config::SetParameterFile("../../config/config.yaml")){ cfg_ok = true;}
    
    if(!cfg_ok){
        LOGE << "config/config.yaml not found";
        IO::Instance().Close();
        return -1;
    }
    Camera Camera;
    UD ud;
    Tool tool;
    Camera.Camera_Init();
    
    tool.Tool_Init();
    ud.UD_Init();
    
    int i = 0;int width = 0;int height = 0;
    std::filesystem::create_directories("../../photo");
    const std::filesystem::path photoDir = std::filesystem::canonical("../../photo");
    Vec3f camera1_pt;
    Vec3f camera2_pt;
    cv::Point2f pt1,pt2;
    cv::Point2f pt1_uv,pt2_uv;
    
    cv::Vec3b rgb_out1,rgb_out2;
    cv::Mat black1 ;
    cv::Mat black2 ;
    while (true)
    {
        
        Camera.Show_camera();
        if(Camera.frame1.empty() || Camera.frame2.empty()){
            continue; 
            }
        
        
        
        if(black1.empty() || black2.empty()){
            width = Camera.frame1.cols;
            height = Camera.frame1.rows;
            black1 = cv::Mat::zeros(height,width,CV_8UC3);
            black2 = cv::Mat::zeros(height,width,CV_8UC3);
            ud.Build_map(height,width);
        }
        
        
        ud.Remap( Camera.frame1, black1,1);
        ud.Remap( Camera.frame2, black2,2);

        int key = cv::waitKey(1);

        cv::imshow("ud1",black1);
        cv::imshow("ud2",black2);
        if(key == 's'){
            std::string path1_ = cv::format("img1_%02d.jpg",i);
            std::string path2_ = cv::format("img2_%02d.jpg",i);
            std::string path1 = (photoDir / path1_).string();
            std::string path2 = (photoDir / path2_).string();
            Camera.Write_down(path1,path2);
        }
        if(key == 'q'){
            break;
        }
        i++;
    }
    cv::destroyAllWindows();
    IO::Instance().Close();
    return 0;
    

}
