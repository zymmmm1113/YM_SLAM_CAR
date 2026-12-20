#ifndef SLAM_SERIAL_H
#define SLAM_SERIAL_H
#include <vector>
#include <atomic>
#include <mutex>
#include <thread>

#include "config.hpp"


namespace YM_SLAM{
    //发：俯视x向前，y向左，z向上
    //FF(0) mode(1) vx(2-3) vy(4-6) wz(6-7) sign(8) FE(9)
    //mode: 0-停止 1-速度
    //vx:x方向速度，mm/s  
    //wz，旋转速度
    //sign:帧号 
    struct LatestServoData{
        int sign = -1;
        double fjr = 0;
        double theta1 = 0;
        double theta2 = 0;
        double theta3 = 0;
        bool fresh = false;
    };
    class SerialComm{
        public:
        SerialComm();
        ~SerialComm();
        bool open();
        void close();
        bool write(const std::vector<uint8_t>& data);
        void startReceiveThread();
        void stopReceiveThread();
        bool getLatestData(LatestServoData& out);

        static void serializePacket(double vx,double wz,int mode,
        int sign,std::vector<uint8_t>& packet);

        static bool parsePacket(const std::vector<uint8_t>& data,int& sign,double& first_joint_rotation,
        double& theta1,double& theta2,double& theta3);

        private:
        void* serial_stream_;
        std::atomic<bool> running_;
        std::thread recv_thread_;
        std::mutex mutex_;
        LatestServoData latest_;

        void receiveLoop();
        
    };

}

#endif