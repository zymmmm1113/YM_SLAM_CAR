//串口收发记录
#ifndef __SLAM_SERIAL_MONITOR_H__
#define __SLAM_SERIAL_MONITOR_H__

#include <cstdint>   // uint8_t / int16_t
#include <cstddef>   // size_t
#include <string>
#include <vector>
#include <mutex>     // OnTx 在控制线程、OnRx 在接收线程，要互斥
#include <chrono>    // 静默超时判断
#include <functional>
namespace YM_SLAM{

    class SerialMonitor{
    public:
        //可调配置 Init 时传入一次
        struct Options{
            bool   log_tx         = true;   // 是否记录"上位机→下位机"的控制帧
            bool   log_rx         = true;   // 是否记录"下位机→上位机"的数据
            int    tx_every       = 1;      // 每 N 帧 TX 记一行。控制线程 10Hz 用 1；
                                            // 如果以后改成 50Hz 发送，务必给 5~10，否则日志爆炸
            int    rx_idle_ms     = 40;     // 收到最后一个字节后，静默多久就把缓冲里剩的吐出去(ms)
            size_t rx_max_keep    = 512;    // 没遇到换行时，最多攒多少字节就强制吐一行（防内存涨）
            int    text_percent   = 60;     // 一段数据里“可打印字符”占比 >= 这个百分比 → 按 ASCII 文本记；
                                            // 否则按 hex 记（下位机的二进制帧会落到这一支）
            bool   decode_frame   = true;   // 是否在收到的数据里找 0xFF....0xFE 的 11 字节帧并解析

            int tx_period_ms = 20;          // 命令下发周期ms 
        };

        // 初始化（可选；不调用就用默认配置，第一次用时也会自动初始化）
        static void Init(const Options& opt);
        static void Init();   // 使用默认配置

        // 上位机发出的 8 字节控制帧：FF mode vxH vxL wzH wzL seq FE
        // 参数 frame : 完整的一帧（serializePacket 的输出）
        static void OnTx(const std::vector<uint8_t>& frame);

        // 下位机发回来的任意字节（长度不定，字符串/二进制混着来都行）
        // 参数 data/len : 本次 read() 到的字节
        static void OnRx(const uint8_t* data, size_t len);

        // 在主循环里周期性调用：负责把"静默超时"的那段数据吐出来
        static void Tick();

        // 强制把缓冲里剩下的全吐出来（退出前、或想立刻看日志时调）
        static void Flush();

        using TxWriter = std::function<bool(double vx, double wz, int mode, int seq)>;
        static void AttachWriter(TxWriter w);            // 上层注入串口写函数
        static void SetCmd(double vx, double wz, int mode); // 视觉线程更新最新命令
        static void StartTx();
        static void StopTx();
    };

}

#endif


