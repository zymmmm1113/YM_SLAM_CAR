#include "serial_monitor.hpp"
#include "logging_io.hpp"        // LOGI / LOGW

#include <algorithm>             // std::find
#include <cstdio>                // snprintf
#include <cstring>               // memset

namespace YM_SLAM{

namespace {

    // ======================= 模块的全部状态（全局一份）=======================
    SerialMonitor::Options  g_opt;                  // 配置（Init 里覆盖）
    std::mutex              g_mtx;                  // 保护下面所有变量：OnTx 在控制线程、OnRx 在接收线程
    std::vector<uint8_t>    g_rx;                   // 还没输出的收到字节（下位机刚发来的数据）
    std::chrono::steady_clock::time_point g_last_rx{};  // 最后一个字节到达的时刻（判"静默超时"）
    bool                    g_rx_has_data = false;  // g_rx 里是不是还有没吐出去的数据
    uint64_t                g_tx_cnt      = 0;      // 上位机已发出的帧数（tx_every 抽稀用）
    uint64_t                g_rx_byte_cnt = 0;      // 下位机累计发回多少字节（调试统计用）
    //TX
    std::mutex   g_cmd_mtx;
    double       g_cmd_vx = 0.0, g_cmd_wz = 0.0;
    int          g_cmd_mode = 0;
    bool         g_cmd_valid = false;
    std::chrono::steady_clock::time_point g_cmd_stamp{};
    SerialMonitor::TxWriter g_writer;
    std::thread  g_tx_thread;
    std::atomic<bool> g_tx_run{false};
    // 一个字节是否算"文本"：可打印 + 常见空白
    inline bool IsTextByte(uint8_t c){
        return (c >= 0x20 && c <= 0x7E) || c == '\r' || c == '\n' || c == '\t';
    }

    // 字节数组转 "FF 01 00" 这种字符串
    std::string ToHex(const uint8_t* p, size_t n){
        static const char kHex[] = "0123456789ABCDEF";   // 十六进制字符表
        std::string s;
        s.reserve(n * 3);                                 // 每字节 2 字符 + 1 空格
        for(size_t i = 0; i < n; ++i){
            if(i) s += ' ';
            s += kHex[(p[i] >> 4) & 0x0F];                // 高 4 位
            s += kHex[p[i] & 0x0F];                       // 低 4 位
        }
        return s;
    }

    // 这段数据里"文本字节"占多少百分比
    int TextPercent(const std::vector<uint8_t>& v){
        if(v.empty()) return 0;
        size_t n = 0;                                     // 文本字节个数
        for(uint8_t c : v) if(IsTextByte(c)) ++n;
        return (int)(100 * n / v.size());
    }

    // 解析 11 字节的 0xFF .... 0xFE 二进制帧（与 SerialComm::parsePacket 同格式）
    // 返回 true 表示解析成功，结果写进 out
    bool DecodeFrame(const uint8_t* p, std::string& out){
        if(p[0] != 0xFF || p[10] != 0xFE) return false;
        const int     sign = (int)(int8_t)p[1];           // 帧号
        const int16_t fjr  = (int16_t)((uint16_t(p[2]) << 8) | p[3]);   // 第一关节角 ×10
        const int16_t t1   = (int16_t)((uint16_t(p[4]) << 8) | p[5]);   // 关节1
        const int16_t t2   = (int16_t)((uint16_t(p[6]) << 8) | p[7]);   // 关节2
        const int16_t t3   = (int16_t)((uint16_t(p[8]) << 8) | p[9]);   // 关节3
        char b[160];                                       // 格式化缓冲
        std::snprintf(b, sizeof(b),
                      "sign=%d fjr=%.1f t1=%.1f t2=%.1f t3=%.1f",
                      sign, fjr / 10.0, t1 / 10.0, t2 / 10.0, t3 / 10.0);
        out = b;
        return true;
    }

    // 在一段收到的数据里搜索 11 字节帧并逐帧打日志
    void DecodeFrames(const std::vector<uint8_t>& v){
        if(!g_opt.decode_frame || v.size() < 11) return;
        size_t i = 0;                                      // 扫描下标
        while(i + 11 <= v.size()){
            if(v[i] == 0xFF && v[i + 10] == 0xFE){         // 头尾都对上才算一帧
                std::string s;
                if(DecodeFrame(&v[i], s)) LOGI << "[RX][FRAME] " << s;
                i += 11;                                   // 跳过这一帧
            }else{
                ++i;
            }
        }
    }

    // 把一段收到的原始字节输出到日志（调用者保证已把数据从 g_rx 里取出来）
    void EmitRx(const std::vector<uint8_t>& v){
        if(v.empty()) return;

        if(TextPercent(v) >= g_opt.text_percent){
            // ---- 文本段：下位机的 UART_SendStr 调试打印走这里 ----
            std::string s;
            s.reserve(v.size() + 16);
            for(uint8_t c : v){
                if(c == '\r') continue;                    // 丢掉回车
                if(c == '\n'){ s += ' '; continue; }       // 换行压成空格，保证一条日志只有一行
                if(c >= 0x20 && c <= 0x7E){
                    s += (char)c;                          // 正常可打印字符，原样
                }else{
                    char b[8];                             // 不可打印 → 转义成 \xNN
                    std::snprintf(b, sizeof(b), "\\x%02X", c);
                    s += b;
                }
            }
            LOGI << "[RX][STR] " << s;
        }else{
            // ---- 二进制段：按 hex 打 ----
            LOGI << "[RX][HEX] " << v.size() << "B: " << ToHex(v.data(), v.size());
        }

        DecodeFrames(v);                                   // 无论哪种，都顺手找一下二进制帧
    }

} // namespace

    // -----------------------------------------------------------------------
    // 初始化：只改配置，其它都是懒初始化的（不调 Init 也能用）
    // -----------------------------------------------------------------------
    void SerialMonitor::Init(const Options& opt){
        std::lock_guard<std::mutex> lk(g_mtx);
        g_opt = opt;
    }

    void SerialMonitor::Init(){
        Init(Options());
    }

    // -----------------------------------------------------------------------
    // 上位机发出的 8 字节控制帧
    //   FF(0) mode(1) vx(2-3) wz(4-5) seq(6) FE(7)
    // -----------------------------------------------------------------------
    void SerialMonitor::OnTx(const std::vector<uint8_t>& frame){
        if(!g_opt.log_tx) return;

        const uint64_t n = g_tx_cnt++;                     // 本帧序号（从 0 开始）
        if(g_opt.tx_every > 1 && (n % (uint64_t)g_opt.tx_every) != 0) return;  // 抽稀

        std::string s = "[TX] ";
        s += ToHex(frame.data(), frame.size());            // 原始十六进制

        // 顺便按协议解出来（解不开就只打 hex，不影响）
        if(frame.size() == 8 && frame[0] == 0xFF && frame[7] == 0xFE){
            const int     mode = frame[1];                                          // 0停车 1速度 2去目标点 3标定
            const int16_t vx   = (int16_t)((uint16_t(frame[2]) << 8) | frame[3]);   // mm/s
            const int16_t wz   = (int16_t)((uint16_t(frame[4]) << 8) | frame[5]);   // mrad/s
            const int     seq  = (int)(int8_t)frame[6];                             // 帧号
            char b[160];
            std::snprintf(b, sizeof(b),
                          " | mode=%d vx=%dmm/s(%.3fm/s) wz=%dmrad/s(%.3frad/s) seq=%d",
                          mode, vx, vx / 1000.0, wz, wz / 1000.0, seq);
            s += b;
        }
        LOGI << s;
    }

    // -----------------------------------------------------------------------
    // 收到下位机发来的字节：先攒着，遇到换行 / 攒太多 就吐一段
    //   （"静默超时"那一路在 Tick() 里做，因为读线程是阻塞在 read 上的，
    //     它自己不知道"对方已经停手了"）
    // -----------------------------------------------------------------------
    void SerialMonitor::OnRx(const uint8_t* data, size_t len){
        if(!g_opt.log_rx || data == nullptr || len == 0) return;

        std::vector<uint8_t> out;                          // 本次要输出的数据（拷贝出来，锁外再打日志）

        {
            std::lock_guard<std::mutex> lk(g_mtx);
            g_rx.insert(g_rx.end(), data, data + len);     // 追加
            g_last_rx      = std::chrono::steady_clock::now();
            g_rx_has_data  = true;
            g_rx_byte_cnt += len;

            // 找最后一个换行符，把到它为止的部分切出来
            size_t pos = g_rx.size();                      // 从尾部往前找
            while(pos > 0 && g_rx[pos - 1] != '\n') --pos;

            if(pos > 0){
                out.assign(g_rx.begin(), g_rx.begin() + pos);
                g_rx.erase(g_rx.begin(), g_rx.begin() + pos);
            }else if(g_rx.size() >= g_opt.rx_max_keep){
                out.swap(g_rx);                            // 一直没换行又攒太多 → 整段吐出去
            }
            if(g_rx.empty()) g_rx_has_data = false;
        }

        EmitRx(out);
    }

    // -----------------------------------------------------------------------
    // 周期调用：对方停手超过 rx_idle_ms 就把缓冲里剩下的吐出来
    // -----------------------------------------------------------------------
    void SerialMonitor::Tick(){
        std::vector<uint8_t> out;
        {
            std::lock_guard<std::mutex> lk(g_mtx);
            if(!g_rx_has_data) return;
            const double idle_ms =
                std::chrono::duration<double, std::milli>(
                    std::chrono::steady_clock::now() - g_last_rx).count();
            if(idle_ms < (double)g_opt.rx_idle_ms) return;
            out.swap(g_rx);                                // 整段取走
            g_rx_has_data = false;
        }
        EmitRx(out);
    }

    // -----------------------------------------------------------------------
    // 强制冲刷（退出前调；或者想立刻在日志里看到数据时调）
    // -----------------------------------------------------------------------
    void SerialMonitor::Flush(){
        std::vector<uint8_t> out;
        {
            std::lock_guard<std::mutex> lk(g_mtx);
            if(g_rx.empty()) return;
            out.swap(g_rx);
            g_rx_has_data = false;
        }
        EmitRx(out);
    }

    void SerialMonitor::AttachWriter(TxWriter w){
        std::lock_guard<std::mutex> lk(g_cmd_mtx);
        g_writer = std::move(w);
    }

    void SerialMonitor::SetCmd(double vx, double wz, int mode){
        std::lock_guard<std::mutex> lk(g_cmd_mtx);
        g_cmd_vx = vx; g_cmd_wz = wz; g_cmd_mode = mode;
        g_cmd_stamp = std::chrono::steady_clock::now();
        g_cmd_valid = true;
    }

    void SerialMonitor::StartTx(){
        if(g_tx_thread.joinable()) return;
        { std::lock_guard<std::mutex> lk(g_cmd_mtx);
          if(!g_writer){ LOGW << "StartTx: 未 AttachWriter"; return; } }
        const int period_ms = std::max(1, g_opt.tx_period_ms);
        g_tx_run.store(true);
        g_tx_thread = std::thread([period_ms]{
            using clk = std::chrono::steady_clock;
            const auto PERIOD = std::chrono::milliseconds(period_ms);
            auto next = clk::now();
            int seq = 0;
            while(g_tx_run.load()){
                next += PERIOD;
                double vx, wz, age; int mode; bool valid;
                SerialMonitor::TxWriter w;
                {
                    std::lock_guard<std::mutex> lk(g_cmd_mtx);
                    vx = g_cmd_vx; wz = g_cmd_wz; mode = g_cmd_mode;
                    valid = g_cmd_valid;
                    age = std::chrono::duration<double>(clk::now() - g_cmd_stamp).count();
                    w = g_writer;
                }
                if(!valid || age > 0.45){ vx = 0.0; wz = 0.0; mode = 0; }  // 视觉停更→停车
                if(w) w(vx, wz, mode, seq++);
                std::this_thread::sleep_until(next);
            }
        });
    }

    void SerialMonitor::StopTx(){
        g_tx_run.store(false);
        if(g_tx_thread.joinable()) g_tx_thread.join();
        SerialMonitor::TxWriter w;
        { std::lock_guard<std::mutex> lk(g_cmd_mtx); w = g_writer; }
        if(w) w(0.0, 0.0, 0, 0);          // 退出补一帧停车
    }

}