#include "logging_io.hpp"

#include <sys/stat.h>    // mkdir()：创建日志目录
#include <sys/types.h>   // mkdir() 需要的类型
#include <cerrno>        // errno / EEXIST：判断"目录已存在"不算错
#include <cstring>       // std::strerror / std::strlen
#include <ctime>         // std::time / localtime_r / struct tm
#include <functional>    // std::hash<std::thread::id>：给线程算一个短 id

namespace YM_SLAM{

    // -----------------------------------------------------------------------
    // 每条线程私有（thread_local）的两个变量。
    // 为什么用 thread_local：日志里要显示"是哪个线程写的"，
    // 每个线程各存一份，读写都不需要加锁。
    // -----------------------------------------------------------------------
    static thread_local std::string t_name = "main";  // 当前线程的名字。
                                                      // 由 IO::SetThreadName() 设置，
                                                      // 线程启动后默认 "main"
    static thread_local unsigned    t_tid  = 0;       // 当前线程的短 id（低 16 位）。
                                                      // 0 表示"还没算过"，用到时才懒计算

    void IO::SetThreadName(const std::string& name){ t_name = name; }

    // 返回当前线程的短 id（十六进制打印，4 位）
    // 懒计算：第一次调用时用 std::hash<std::thread::id> 算出来存进 t_tid，
    //         之后直接读，避免每行日志都去算一次 hash
    static unsigned CurTid(){
        if(t_tid == 0){
            t_tid = (unsigned)(std::hash<std::thread::id>{}(std::this_thread::get_id()) & 0xFFFFu);
        }
        return t_tid;
    }

    // 生成毫秒级时间戳字符串："2026-01-01 12:00:00.123"
    static std::string NowStr(){
        using namespace std::chrono;
        const auto      now = system_clock::now();      // 当前墙上时间点（可跨进程比较）
        const long long ms  = duration_cast<milliseconds>(now.time_since_epoch()).count() % 1000;
                                                        // 毫秒余数（0~999），
                                                        // 取模 1000 只保留"秒以内"的部分
        const std::time_t tt = system_clock::to_time_t(now);  // 转成 time_t 才能拆分年月日
        struct tm tmv;                                  // 拆分后的日历时间（年月日时分秒）
        localtime_r(&tt, &tmv);                         // 线程安全版 localtime（不是 localtime！）
        char buf[80];                                   // 格式化输出缓冲，够放 30 个字符
        std::snprintf(buf, sizeof(buf), "%04d-%02d-%02d %02d:%02d:%02d.%03d",
                      tmv.tm_year + 1900,               // tm_year 是"距 1900 年"，要 +1900
                      tmv.tm_mon + 1,                   // tm_mon 是 0~11，要 +1
                      tmv.tm_mday,                      // 日 1~31
                      tmv.tm_hour, tmv.tm_min, tmv.tm_sec,   // 时分秒
                      (int)ms);                         // 毫秒
        return std::string(buf);
    }

    // 生成文件名用的时间戳："20260101_120000"
    static std::string StampForFile(){
        const std::time_t tt = std::time(nullptr);      // 当前时间
        struct tm tmv;                                  // 拆分后的日历时间
        localtime_r(&tt, &tmv);
        char buf[32];                                   // 文件名片段缓冲
        std::snprintf(buf, sizeof(buf), "%04d%02d%02d_%02d%02d%02d",
                      tmv.tm_year + 1900, tmv.tm_mon + 1, tmv.tm_mday,
                      tmv.tm_hour, tmv.tm_min, tmv.tm_sec);
        return std::string(buf);
    }

    // mkdir -p：逐级创建目录，已存在不算失败
    static bool MakeDir(const std::string& dir){
        if(dir.empty()) return true;                 // 空目录名 = 当前目录，直接算成功
        std::string cur;                             // 逐字符累积出来的"当前路径前缀"，
                                                     // 例如 "log/a/b" 会依次得到 "log"、"log/a"
        for(size_t i = 0; i < dir.size(); ++i){      // i：字符下标
            cur += dir[i];
            if(dir[i] == '/' || i + 1 == dir.size()){   // 碰到分隔符或到了末尾 = 一级完整目录
                std::string one = cur;                  // one：这一次要 mkdir 的目录名
                while(!one.empty() && one.back() == '/') one.pop_back();  // 去掉尾部 '/'
                if(one.empty() || one == ".") continue; // "./log" 这种不用创建
                if(::mkdir(one.c_str(), 0755) != 0 && errno != EEXIST){
                    // 0755 = rwxr-xr-x，普通权限即可
                    // EEXIST = 目录早就有了，不算错误
                    std::fprintf(stderr, "[IO] mkdir %s 失败: %s\n",
                                 one.c_str(), std::strerror(errno));
                    return false;
                }
            }
        }
        return true;
    }

    // 单例取用。函数局部静态：第一次调用时构造，之后直接返回同一份，
    // 且 C++11 保证这个构造过程线程安全
    IO& IO::Instance(){
        static IO inst;
        return inst;
    }

    IO::~IO(){ Close(); }   // 兜底：就算 main 里忘了 Close，退出时也能把队列刷完

    bool IO::Init(const std::string& log_dir,   // 日志目录，如 "log"
                  const std::string& prefix,    // 文件名前缀，如 "slam"
                  LogLevel min_level,           // 级别门槛
                  bool echo_console,            // 是否同时打到终端
                  bool async_write){            // 是否用后台线程写
        {
            std::lock_guard<std::mutex> lk(mtx_);   // lk：作用域锁，保护下面的成员赋值
            if(ready_.load()) return true;           // 已经初始化过，直接返回成功
            dir_ = log_dir;                          // 记下目录
            prefix_ = prefix;                        // 记下前缀
            min_level_ = min_level;                  // 记下级别门槛
            echo_ = echo_console;                    // 记下是否镜像到终端
            async_ = async_write;                    // 记下写模式
            quit_ = false;

            if(!MakeDir(dir_)) return false;         // 建目录失败（权限/磁盘满）
            if(!OpenFile())    return false;         // 打开文件失败

            ready_ = true;                           // 从这里开始，Write() 才真正干活
            if(async_) writer_ = std::thread(&IO::WriterLoop, this);
                                                    // 只有异步模式才建写线程
        }
        // ★ 注意：必须出了上面那个 {} 才能调 Write。
        //   否则 Write 里再拿一次 mtx_ 会自死锁（std::mutex 不可重入）
        Write(LogLevel::Info, "===== 日志开始 " + path_ + " =====");
        return true;
    }

    bool IO::OpenFile(){
        path_ = dir_ + "/" + prefix_ + "_" + StampForFile() + ".txt";
                                        // 文件名带时间戳：每次运行一个独立文件，
                                        // 不会越写越大，也不会覆盖上一次的证据
        ofs_.open(path_.c_str(), std::ios::out | std::ios::trunc);
                                        // trunc：同名的罕见情况下直接覆盖
        if(!ofs_.is_open()){
            std::fprintf(stderr, "[IO] 打不开日志文件 %s\n", path_.c_str());
            return false;
        }
        return true;
    }

    // -----------------------------------------------------------------------
    // 组装并投递一行日志。
    // 会被"视觉线程 / 控制线程 / BA 线程"同时调用：
    //   过滤 → 拼字符串 → （同步写 或 入队后立刻返回）
    // 全程只有一次很短的锁，不会碰到磁盘
    // -----------------------------------------------------------------------
    void IO::Write(LogLevel lv, const std::string& text){
        if((int)lv < (int)min_level_) return;    // 级别不够：连字符串都不拼，开销≈0

        const size_t kPrefixHint = 80;           // 前缀长度预估值：时间戳23 + 级别3
                                                 // + 线程名/tid 约16 + 分隔符约6，给 80 足够
        std::string line;                        // line：最终要写出去的一整行（含换行）
        line.reserve(text.size() + kPrefixHint); // 预分配，避免多次扩容
        line += '[';
        line += NowStr();                        // 段1：毫秒时间戳
        line += "] [";
        line += LevelChar(lv);                   // 段2：级别字母 D/I/W/E
        line += "] [";
        line += t_name;                          // 段3：线程名
        {
            char tb[16];                         // tb：把 tid 格式化成十六进制的临时缓冲
            std::snprintf(tb, sizeof(tb), "/%04x", CurTid());
            line += tb;
            line += ']';                         // 补上"线程名/tid"的右括号
        }
        line += ' ';
        line += text;                            // 段4：正文
        line += '\n';                            // 统一换行：正文里不需要自己加

        if(!ready_.load()){
            // Init 之前 / Close 之后：退回 stderr，至少不会凭空消失
            std::fwrite(line.data(), 1, line.size(), stderr);
            std::fflush(stderr);
            return;
        }

        if(!async_){
            // ---------- 同步模式 ----------
            // 调用线程直接把这一行写进文件并 flush。
            // 好处：进程被 kill / 断电，最后一行也在文件里。
            // 坏处：磁盘慢的时候会卡住调用线程 —— 所以控制环里别用这个模式。
            std::lock_guard<std::mutex> lk(mtx_);   // lk：同步模式下 ofs_ 也要被保护
            ofs_.write(line.data(), (std::streamsize)line.size());
            ofs_.flush();
            if(echo_) Echo(line);
            return;
        }

        // ---------- 异步模式 ----------
        std::lock_guard<std::mutex> lk(mtx_);       // lk：只保护队列操作
        if(queue_.size() >= max_queue_){
            ++drop_cnt_;                            // 记一笔"丢了一行"（写线程会汇报总数）
            return;                                 // ★绝不阻塞：宁可丢日志也不能丢控制
        }
        queue_.emplace_back(std::move(line));       // std::move：把字符串所有权搬进队列，不拷贝
        cv_.notify_one();                           // 叫醒写线程
    }

    // 后台写线程主循环：取一行 → 写文件 → 按策略 flush
    void IO::WriterLoop(){
        std::string line;                           // line：本次从队列取出的一整行
        for(;;){
            {
                std::unique_lock<std::mutex> lk(mtx_);  // lk：条件变量必须配 unique_lock
                cv_.wait(lk, [&]{                       // 队列空时在这里休眠，不占 CPU；
                                                        // 三个唤醒条件任一满足就继续
                    return quit_ || !queue_.empty() || flush_req_.load();
                });

                if(!queue_.empty()){
                    line = std::move(queue_.front());   // 取出队首（现在队列里只有这一行是有效的）
                    queue_.pop_front();                  // 弹出
                    if(drop_cnt_ > 0 && queue_.empty()){
                        // 队列终于追上了：把这段时间丢掉的条数补记一行，
                        // 否则事后看日志会以为"那段时间没日志"而不是"日志被丢了"
                        char b[128];                     // b：汇报文本的临时缓冲
                        std::snprintf(b, sizeof(b),
                                      "（磁盘写入跟不上，已丢弃 %zu 行日志）\n", drop_cnt_);
                        ofs_.write(b, (std::streamsize)std::strlen(b));
                        drop_cnt_ = 0;                   // 汇报完清零
                    }
                }else{
                    line.clear();
                    if(quit_ && queue_.empty()) break;   // 要退出且队列已排空 → 收工
                }
            }

            if(!line.empty()){
                ofs_.write(line.data(), (std::streamsize)line.size());
                if(!ofs_.good()){
                    // 磁盘满 / 文件被删：只能在 stderr 报警，不能抛异常
                    std::fprintf(stderr, "[IO] 写日志失败（磁盘满？）\n");
                }
                if(echo_) Echo(line);               // 镜像到终端

                // W/E 级别必须马上落盘（错误信息最不能被断电吃掉），
                // 其他级别按 flush_every_ 批量落盘
                const bool important =              // important：本行是不是 W/E 级别
                    line.find("] [W]") != std::string::npos ||
                    line.find("] [E]") != std::string::npos;
                if(important || ++since_flush_ >= flush_every_){
                    since_flush_ = 0;               // 计数清零
                    ofs_.flush();
                }
            }
            if(flush_req_.exchange(false)) ofs_.flush();   // Flush() 的请求：刷一次后清标志
        }
        ofs_.flush();                               // 退出前最后刷一次
    }

    // 把一行原样打到终端。用 fwrite 而不是 std::cout：
    // fwrite 是线程安全的、不会和你别处用的 cout 抢同一个缓冲区状态
    void IO::Echo(const std::string& line){
        std::fwrite(line.data(), 1, line.size(), stdout);
        std::fflush(stdout);
    }

    // 立刻落盘。关键节点（发车前、进关键动作前）调一次
    void IO::Flush(){
        if(!ready_.load()) return;
        if(async_){
            // 异步模式：只能"等队列排空 + 请求写线程 flush"，
            // 因为 ofs_ 是写线程独占的，直接在这里 flush 会有竞争
            for(int i = 0; i < 500; ++i){            // i：轮询次数，500×2ms ≈ 最多等 1 秒
                {
                    std::lock_guard<std::mutex> lk(mtx_);   // lk：只为看 queue_.size()
                    if(queue_.empty()) break;
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
            }
            flush_req_ = true;                      // 请求写线程刷一次
            cv_.notify_one();
            std::this_thread::sleep_for(std::chrono::milliseconds(3));
                                                    // 给写线程 3ms 把 flush 做完
        }else{
            std::lock_guard<std::mutex> lk(mtx_);   // lk：同步模式下 ofs_ 由调用者保护
            if(ofs_.is_open()) ofs_.flush();
        }
    }

    void IO::Close(){
        {
            std::lock_guard<std::mutex> lk(mtx_);   // lk：改 quit_ 必须和 queue_ 一起被看到
            if(!ready_.load()) return;              // 没初始化过或已经关过，直接返回
            quit_ = true;                           // 告诉写线程：排空队列后退出
            cv_.notify_all();                       // 叫醒可能正在 wait 的写线程
        }
        if(writer_.joinable()) writer_.join();      // 等它把队列写完再往下走
                                                    //（同步模式没建线程，joinable=false）

        std::lock_guard<std::mutex> lk(mtx_);       // lk：最后关文件
        if(ofs_.is_open()){ ofs_.flush(); ofs_.close(); }
        ready_ = false;                             // 之后再写日志会自动退回 stderr
        quit_  = false;                             // 复位，允许重新 Init
    }

} // namespace YM_SLAM