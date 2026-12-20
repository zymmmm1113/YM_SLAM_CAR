#include "include/undistored.hpp"
#include "include/camera.hpp"
using namespace YM_SLAM;

int main(){
    IO::Instance().Init("log", "take_photo", LogLevel::Info, true, true);
    
    bool cfg_ok = false;
    if(Config::SetParameterFile("../config/config.yaml")){ cfg_ok = true;}
    
    if(!cfg_ok){
        LOGE << "config/config.yaml not found";
        IO::Instance().Close();
        return -1;
    }

    Camera Camera;
    Camera.Camera_Init();
    int i = 0;
    std::filesystem::create_directories("../photo");
    const std::filesystem::path photoDir = std::filesystem::canonical("../photo");
    while (true)
    {
        
        Camera.Show_camera();
        int key = cv::waitKey(1);
        if(key == 's'){
            std::string path1_ = cv::format("img1_%02d.jpg",i);
            std::string path2_ = cv::format("img2_%02d.jpg",i);
            std::string path1 = (photoDir / path1_).string();
            std::string path2 = (photoDir / path2_).string();
            Camera.Write_down(path1,path2);
            i++;
        }
        if(key == 'q'){
            break;
        }
        
    }
    cv::destroyAllWindows();
    IO::Instance().Close();
    return 0;
}