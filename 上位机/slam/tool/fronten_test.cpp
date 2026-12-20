//LD_LIBRARY_PATH=/usr/lib/aarch64-linux-gnu ./fronten_test mode sign
//mode 0:停车 1：巡航 2：target
//sign 0 关闭可视化 1开启可视化
#include "camera.hpp"
#include "fronten.hpp"
#include "viewer.hpp"
#include "keep_direction.hpp"
#include "seria_comm.hpp"
#include "logging_io.hpp"
#include "serial_monitor.hpp"
#include "avoid_trash.hpp"
#include <chrono>
#include <csignal>
#include <atomic>
#include <cstdlib>
#include <string>
#include <thread>
#include <mutex>
using namespace YM_SLAM;

// 无可视化时没有窗口可关，用 Ctrl+C退出
static std::atomic<bool> g_quit{false};
static void RequestQuit(int){ g_quit.store(true); }

// 串口包按字节打印成 "FF 01 00 96 00 32 00 FE"
static std::string PacketToHex(const std::vector<uint8_t>& packet){
    static const char* hex = "0123456789ABCDEF";
    std::string s;
    s.reserve(packet.size() * 3);
    for(size_t i = 0; i < packet.size(); ++i){
        if(i) s += ' ';
        s += hex[packet[i] >> 4];
        s += hex[packet[i] & 0x0F];
    }
    return s;
}

int main(int argc, char** argv)
{
    IO::Instance().Init("log", "fronten_test", LogLevel::Info, false, true);
    std::signal(SIGINT, RequestQuit);
    std::signal(SIGTERM, RequestQuit);
    //全局时间
    IO::SetThreadName("vision_on");
    long nframe = 0;
    double sum_grab = 0,sum_proc = 0,sum_view = 0,sum_ctrl = 0,sum_avoid = 0;//抓取图像，解析位姿，可视化,控制累计耗时
    long n_stat = 0;//本轮统计帧数
    auto t_stat = std::chrono::steady_clock::now();//起始时刻

    // argv[1]: mode 0停车 1巡航 2target；argv[2]: sign 0关可视化 1开可视化(默认)
    const int arg_mode = (argc > 1) ? std::atoi(argv[1]) : 1;
    const bool enable_view = (argc > 2) ? (std::atoi(argv[2]) != 0) : true;
    LOGI << "mode=" << arg_mode << " 可视化=" << (enable_view ? "开启" : "关闭");

    // 允许从 build/ 或工程根目录启动
    const char* candidates[] = {
        "../config/config.yaml",
        "config/config.yaml",
        "../../config/config.yaml",
    };
    bool cfg_ok = false;
    for (const char* p : candidates) {
        bool ok = false;
        try {
            ok = Config::SetParameterFile(p);
        } catch (const cv::Exception& e) {
            ok = false;
        }
        if (ok) {
            LOGI << "config -> " << p;
            cfg_ok = true;
            break;
        }
    }
    if (!cfg_ok) {
        LOGE << "config.yaml not found (tried ../config, config, ../../config)";
        IO::Instance().Close();
        return -1;
    }

    Camera camera;
    camera.Camera_Init();

    Fronten front;
    front.Init();

    Edgedetector ed;
    ed.Init(front.Get_K(),front.baselinem());
    Avoider avoider;
    avoider.Init();

    Viewer viewer;
    if (enable_view) viewer.Init(1280, 720, "Stereo VO");

    

    Keep_direction ctrl;
    Vec3 Target_P = ctrl.get_target();
    bool goal_set = false;

    if(arg_mode == 0){
        ctrl.setStop();
        LOGI << "停车";
    }else if(arg_mode == 2){
        
        LOGI << "去目的地 ";
        
    }else{
        ctrl.setHeading(0.10);
        LOGI << " 航向保持 v = 0.50m";
    }

    SerialComm serial;
    const bool serial_ok = serial.open();
    if(!serial_ok) LOGW << "串口未打开";

    //串口收发配置
    SerialMonitor::Options so;
    so.log_tx = true;//上位机发送出去的8字节控制帧
    so.log_rx = true;//下位机发送的数据
    so.tx_every = 5;//每5帧记录一行
    so.rx_idle_ms = 40;//下位机停止发送40ms就把缓冲区的一段读出来
    SerialMonitor::Init(so);

    if(serial_ok){
        SerialMonitor::AttachWriter([&](double vx, double wz, int mode, int seq){
            std::vector<uint8_t> pkt;
            serial.serializePacket(vx, wz, mode, seq, pkt);

            static int log_cmd_cnt = 0;
            if (++log_cmd_cnt % 20 == 1) {              // 50Hz 下 0.4s 一行，跟以前一样
                LOGI << "cmd mode = " << mode
                     << " vx= " << vx << " m/s"
                     << " wz= " << wz << " rad/s"
                     << " 滤波之后 vx=" << ctrl.measuredV().x()
                     << " packet= " << PacketToHex(pkt);
            }

            return serial.write(pkt);
        });
        serial.startReceiveThread();
        SerialMonitor::StartTx();
    }


    

    

    //long nframe = 0;
    long n_grab_fail = 0;
    
    while (!g_quit.load() && (!enable_view || !viewer.ShouldQuit())) {
        cv::Mat l, r;
        double t = 0.0;//时间戳平均
        const auto t0 = std::chrono::steady_clock::now();
        if (!camera.Grab_steamer(l, r, t)) {
            if (++n_grab_fail % 60 == 1)
                LOGW << "grab failed x" << n_grab_fail;
            continue;
        }
        const auto t1 = std::chrono::steady_clock::now();//t1-t0 抓图时间
        n_grab_fail = 0;

        const bool pose_ok = front.Process(t, l, r);
        const auto t2 = std::chrono::steady_clock::now();//t2-t1 解位姿耗时
        const Frame& F = front.Current();
        //控制
        if(arg_mode == 2 && !goal_set && pose_ok && F.t > 0.0){
            const Vec3 Target_P = ctrl.get_target();   // ★ 从 config 读目标点（世界系）
            ctrl.setGo2target(Target_P,0.10);
            goal_set = true;
            LOGI << "target = "<<Target_P.transpose();
        }
        BaseCmd c = ctrl.update(F,pose_ok);
        const auto t3 = std::chrono::steady_clock::now();//t3-t2控制耗时

        //避障
        const auto ta0 = std::chrono::steady_clock::now();
        ed.Detect(front.Get_l8(), front.Get_r8());   // 结构张量→谱分解→纵向边缘→测距
        const double now_s = std::chrono::duration<double>(      // 当前时刻(s)，避障状态机用
            std::chrono::steady_clock::now().time_since_epoch()).count();
        c = avoider.Apply(c, ed, now_s);                    // 有障碍就覆盖成避让指令
        SerialMonitor::SetCmd(c.vx, c.wz, c.mode);
        sum_avoid += std::chrono::duration<double>(
            std::chrono::steady_clock::now() - ta0).count();

        //可视化
        if (enable_view) viewer.Render(front.Current(), pose_ok);
        const auto t4 = std::chrono::steady_clock::now();//t4-t3可视化耗时

        //计时
        sum_grab += std::chrono::duration<double>(t1-t0).count();
        sum_proc += std::chrono::duration<double>(t2-t1).count();
        sum_ctrl += std::chrono::duration<double>(t3-t2).count();
        sum_view += std::chrono::duration<double>(t4-t3).count();
        ++n_stat;
        ++nframe;

        if(nframe % 30 == 0){
            const double el = std::chrono::duration<double>(std::chrono::steady_clock::now()-t_stat).count();
            const Frame& F = front.Current();
            LOGI <<" 上位机频率= "<<(n_stat / (std::max(1e-6,el))) << " Hz"
                 <<" 抓图= "<<sum_grab/n_stat<<" s"
                 <<" 解位姿= "<<sum_proc/n_stat<<" s"
                 <<" 控制= " <<sum_ctrl/n_stat<<" s"
                 <<" 避障= "<<sum_avoid/n_stat<<" s" 
                 <<" 可视化= "<<sum_view/n_stat<<" s"
                 <<" 特征 = " <<F.feats.size()
                 <<" 障碍 = " <<(ed.HasOb() ? 1 : 0)  
                 <<" 边数 = " <<ed.Edges().size()           
                 <<" pose= " <<(pose_ok ? "ok" : "LOST");
            sum_ctrl = sum_grab = sum_proc = sum_view = sum_avoid = 0.0;
            n_stat = 0;
            t_stat = std::chrono::steady_clock::now();
        }

        
        

    }
    SerialMonitor::StopTx();
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    serial.stopReceiveThread();
    SerialMonitor::Flush();
    serial.close();

    front.Stop();
    if (enable_view) cv::destroyAllWindows();
    IO::Instance().Close();
    return 0;
}
