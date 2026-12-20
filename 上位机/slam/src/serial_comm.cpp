#include "seria_comm.hpp"
#include "logging_io.hpp"
#include "serial_monitor.hpp"
#include <libserial/SerialStream.h>
#include <cmath>
#include <algorithm>

namespace YM_SLAM{
    class SerialStreamHolder {
    public:
    LibSerial::SerialStream stream;
    };
    SerialComm::SerialComm() : serial_stream_(new SerialStreamHolder()),running_(false){}
    SerialComm::~SerialComm() {stopReceiveThread();close();delete static_cast<SerialStreamHolder*>(serial_stream_);}

    bool SerialComm::open(){
        std::string port = Config::Get<std::string>("serial.port");
        
        
        try{
            auto& ser = static_cast<SerialStreamHolder*>(serial_stream_)->stream;
            ser.Open(port);
            ser.SetBaudRate(LibSerial::BaudRate::BAUD_115200);
            ser.SetCharacterSize(LibSerial::CharacterSize::CHAR_SIZE_8);
            ser.SetParity(LibSerial::Parity::PARITY_NONE);
            ser.SetStopBits(LibSerial::StopBits::STOP_BITS_1);
            ser.SetFlowControl(LibSerial::FlowControl::FLOW_CONTROL_NONE);
            // 读超时 0.1s：没有数据时 read 也能返回，退出时读线程不会卡死在 read 上
            ser.SetVMin(0);
            ser.SetVTime(1);
            return true;
        }catch (const std::exception& e) {
        LOGE << "Serial open error: " << e.what();
        return false;
    }
    }

    void SerialComm::close(){
        auto& ser = static_cast<SerialStreamHolder*>(serial_stream_)->stream;
        if(ser.IsOpen()) ser.Close();
    }
 
    bool SerialComm::write(const std::vector<uint8_t>& data){
        auto& ser = static_cast<SerialStreamHolder*>(serial_stream_)->stream;
        if(!ser.IsOpen()) return false;
        try{
            //   读线程的 read() 没读满会把流置成 failbit/eofbit，一旦置上，
            //   这个流上后续的 write() 什么都不做、也不抛异常（sentry 直接失败），
            //   表现就是"日志里有 [TX]，但串口线上一个字节都没发出去"。写之前先复位。
            if(ser.fail() || ser.eof() || ser.bad()) ser.clear();

            ser.write(reinterpret_cast<const char*>(data.data()),
                    static_cast<std::streamsize>(data.size()));
            ser.DrainWriteBuffer();          // ★

            // ★ 写完验一次流状态：坏了要报出来，不能当成写成功
            if(ser.fail()){
                LOGE << "串口写失败(流状态异常)，已复位";
                ser.clear();
                return false;
            }

            SerialMonitor::OnTx(data);       // 只有真写成功才记 [TX]
            return true;
        }catch(const std::exception& e){
            ser.clear();
            LOGE << "Serial write error: " << e.what();
            return false;
        }
    }

    void SerialComm::startReceiveThread(){
        if(running_) return;
        running_ = true;
        recv_thread_ = std::thread(&SerialComm::receiveLoop,this);
    }

    void SerialComm::stopReceiveThread(){
        running_ = false;
        // 先等读线程退出再关串口，避免关掉 fd 时它仍阻塞在 read() 上
        if(recv_thread_.joinable()) recv_thread_.join();
        close();
    }

    bool SerialComm::getLatestData(LatestServoData& out){
        std::lock_guard<std::mutex> lock(mutex_);
        if(latest_.fresh){
            out = latest_;
            latest_.fresh = false;
            return true;
        }
        return false;
    }

    void SerialComm::receiveLoop(){
        auto& ser = static_cast<SerialStreamHolder*>(serial_stream_)->stream;
        while(running_){
            if(!ser.IsOpen()){
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
                continue;
            }

            // 【改】一次读最多 64 字节（原来是死等 11 字节）。
            //      下位机现在发的是 ASCII 调试串（" find STEP1 find VX:200 ..."），
            //      按 11 字节定长读会把字符串切碎，parsePacket 也永远认不出来。
            std::vector<uint8_t> buffer(64);           // 本次读缓冲
            std::streamsize bytes = 0;                 // 实际读到多少
            try{
                // ★【关键】read() 只要没读满 64 字节就会把流置成 failbit。
                //   而一旦置上，这个流上后面所有的 read()/write() 都会静默失败
                //   （不抛异常、什么都不做）→ 这就是"日志里有 [TX]，但车不动"的根因。
                if(ser.fail() || ser.eof() || ser.bad()) ser.clear();   // 读之前先清

                ser.read(reinterpret_cast<char*>(buffer.data()), (std::streamsize)buffer.size());
                bytes = ser.gcount();

                ser.clear();                           // ★ 读完立刻清，别影响下一轮和 write()
            }catch(const std::exception& e){
                ser.clear();                           // ★ 异常也要清
                if(!running_) break;                   // 退出时 close() 引发的异常，正常走人
                LOGW << "串口读异常: " << e.what();
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
                continue;
            }
            if(bytes <= 0){                            // 没读到时睡一下，别空转把 CPU 吃满
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
                continue;
            }
            buffer.resize((size_t)bytes);

            // 【新增】原样记进日志（ASCII/hex 自动判断，帧也顺手解析）
            SerialMonitor::OnRx(buffer.data(), buffer.size());

            // 老的二进制帧解析：只有真的凑够 11 字节才试
            if(buffer.size() == 11){
                int sign; double fjr, t1, t2, t3;
                if(parsePacket(buffer, sign, fjr, t1, t2, t3)){
                    LOGI << "Serial recv: sign=" << sign
                         << " angles=" << fjr << "," << t1 << "," << t2 << "," << t3;
                    std::lock_guard<std::mutex> lock(mutex_);
                    latest_.sign = sign; latest_.fjr = fjr;
                    latest_.theta1 = t1; latest_.theta2 = t2; latest_.theta3 = t3;
                    latest_.fresh = true;
                }
            }
        }
    }
    //发：俯视x向前，y向左，z向上
    //FF(0) mode(1) vx(2-3)  wz(4-5) sign(6) FE(7)
    //mode: 0-停止 1-速度
    //vx:x方向速度，mm/s  
    //wz，旋转速度
    //sign:帧号 
    void SerialComm::serializePacket(double vx,double wz,int mode,
        int sign,std::vector<uint8_t>& packet){
            int16_t vx_ = static_cast<int16_t>(std::round(vx*1000));//mm
            
            int16_t wz_ = static_cast<int16_t>(std::round(wz*1000));
            int8_t mode_ = mode;
            int8_t sign_ = sign;
            
            packet.clear();
            packet.push_back(0xFF);
            packet.push_back(static_cast<uint8_t>(mode_));
            packet.push_back((vx_>>8)&0xFF);
            packet.push_back(vx_ & 0xFF);
            packet.push_back((wz_ >> 8) & 0xFF);
            packet.push_back(wz_ & 0xFF);
            packet.push_back(static_cast<uint8_t>(sign_));
            
            packet.push_back(0xFE);

        }
    bool SerialComm::parsePacket(const std::vector<uint8_t>& data,int& sign,double& first_joint_rotation,
    double& theta1,double& theta2,double& theta3){
        static std::vector<uint8_t> buffer;
        buffer.insert(buffer.end(), data.begin(), data.end());
        while (true) {
            auto head = std::find(buffer.begin(), buffer.end(), 0xFF);
            if (head == buffer.end()){
                buffer.clear();
                return false;
            }
            if (head == buffer.end() || (buffer.end() - head) < 11) return false;
            if (*(head + 10) != 0xFE) {
                buffer.erase(buffer.begin(), head + 1);
                continue;
            }
            int8_t sgn = *(head + 1);
            int16_t fjr = (static_cast<int16_t>(*(head + 2)) << 8) | *(head + 3);
            int16_t t1  = (static_cast<int16_t>(*(head + 4)) << 8) | *(head + 5);
            int16_t t2  = (static_cast<int16_t>(*(head + 6)) << 8) | *(head + 7);
            int16_t t3  = (static_cast<int16_t>(*(head + 8)) << 8) | *(head + 9);
            first_joint_rotation = fjr / 10.0;
            theta1 = t1 / 10.0;
            theta2 = t2 / 10.0;
            theta3 = t3 / 10.0;
            sign = static_cast<int>(sgn);
            buffer.erase(buffer.begin(), head + 11);
            return true;
        }  
    }

}