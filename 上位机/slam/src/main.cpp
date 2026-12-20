
#include "common.hpp"
#include "config.hpp"
#include "camera.hpp"
#include "tool.hpp"
#include "stereo_rect.hpp"
#include "stereo.hpp"
using namespace YM_SLAM;

int main(){
    IO::Instance().Init("log", "slam", LogLevel::Info, true, true);

    int i = 0;int width = 0;int height = 0;
    
    bool cfg_ok = false;
    if(Config::SetParameterFile("../../config/config.yaml")){ cfg_ok = true;}
    
    if(!cfg_ok){
        LOGE << "config/config.yaml not found";
        IO::Instance().Close();
        return -1;
    }

    Camera camera;
    Stereo_Rect ste_r;
    Tool tool;
    Stereo ste;

    Mat33f K_new;
    float baseline;

    camera.Camera_Init();
    ste_r.Stereo_Rect_Init(K_new,baseline);
    tool.Tool_Init(K_new,K_new);
    ste.Stereo_Init(K_new,K_new,Mat33f::Identity(),Vec3f(baseline,0.0f,0.0f));
    
    cv::Mat black1,black2;
    
    while(true){
        cv::Mat l,r;double t;
        if(black1.empty() || black2.empty()){
            ste_r.Build_map();
        }

        if(!camera.Grab_steamer(l,r,t))continue;
        
        ste_r.Remap_Fast(l,black1,1,3);
        ste_r.Remap_Fast(r,black2,2,3
        );
        int key = cv::waitKey(1);
        cv::imshow("ud1",black1);
        cv::imshow("ud2",black2);

        if(key=='q'){
            break;
        }

    }
    cv::destroyAllWindows();
    IO::Instance().Close();
    return 0;




}

