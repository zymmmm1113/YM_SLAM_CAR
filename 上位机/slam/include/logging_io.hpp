#ifndef __SLAM__IO__H__
#define __SLAM__IO__H__

#include <string>
#include <deque>
#include <mutex>
#include <thread>
#include <condition_variable>
#include <atomic>
#include <fstream>
#include <sstream>
#include <iostream>
#include <chrono>
#include <cstdio>

namespace YM_SLAM{
    //Debug:调参数使用，打印每一帧细节
    //Info:正常运行,查看帧率、指令等内容
    //Warn: 不影响运行但必须留意：位姿跳变
    //Error： 功能不可用，程序崩溃原因
    enum class LogLevel : int {Debug = 0,Info = 1,Warn = 2,Error = 3};

    //压成一个字节
    inline char LevelChar(LogLevel lv){
        switch ((lv))
        {
        case LogLevel::Debug : return 'D';
        case LogLevel::Info  : return 'I';
        case LogLevel::Warn  : return 'W';
        case LogLevel::Error : return 'E';
        }
        return '?';
    }
    class IO {
        public:
        //入口,保证他一定存在
        static IO& Instance();

        /**
         * @brief 初始化
         * @param log_dir  日志目录
         * @param prefix   日志前缀
         * @param min_level        通知等级，低于等级直接丢弃不输出
         * @param echo_console     是否终端输出
         * @param async_write      true:后台线程写（跑车用）,false:同步写，每行输出，留住崩溃前的日志,会卡住线程
        */        
        bool Init(const std::string& log_dir = "log",
                  const std::string& prefix  = "slam",
                  LogLevel min_level       = LogLevel::Info,
                  bool  echo_console       = true,
                  bool  async_write        = true);
        //退出线程
        void Close();
        //立刻落盘保留日志，防止程序崩溃造成日志丢失
        void Flush();
        //写入,用LOGx宏调用
        /**
         * @param lv     这一行的级别
         * @param text   已经拼接好的正文 
         */
        void Write(LogLevel lv,const std::string& text);
        //线程名字，控制线程命名为ctrl,ba优化定义为ba....
        static void SetThreadName(const std::string& name);
        //日志系统是否可写
        bool Ready() const {return ready_.load();}
        //本次日志完整路径
        const std::string& Path() const {return path_;}
        private:
        IO() = default;//通过Instance调用
        ~IO();//兜底close,防止忘记官
        IO(const IO&) = delete; //禁止拷贝
        IO& operator = (const IO&) = delete;//禁止赋值

        void WriterLoop();//后台线程主循环
        void Echo(const std::string& line); // 打到终端上
        bool OpenFile(); //按照path_打开ofstream
        
        std::ofstream ofs_;//日志文件流，只写不读，不用上锁

        std::string path_;//日志完整路径
        std::string dir_;//日志目录
        std::string prefix_;//文件名前缀

        LogLevel min_level_ = LogLevel::Info;
        bool echo_ = true;//同时输出到中端
        bool async_ = true; //后台线程写文件，false:同步写

        std::mutex   mtx_;
        std::condition_variable cv_;      //休眠与唤醒
        std::deque<std::string> queue_;  //队列
        std::thread  writer_;//后台写线程

        std::atomic<bool> flush_req_{false};
        bool quit_ = false;

        size_t max_queue_ = 8192;//队列上限
        size_t flush_every_ = 32;//累计写多少行flush一次

        size_t since_flush_ = 0; //距离上一次flush写了多少行
        size_t drop_cnt_ = 0;    //因为队列满被丢弃的行数


        std::atomic<bool> ready_{false};//是否已经初始化成功

    };

    class LogLine{
            public:

            //用<<塞入
            explicit LogLine(LogLevel lv) : lv_(lv){};
            ~LogLine(){IO::Instance().Write(lv_,ss_.str());}
            //int double string eigen cv::point
            template<typename T>
            LogLine& operator<<(const T& v){ss_ << v; return *this;}
            //std::endl,std::fixed,std::hex
            LogLine& operator<<(std::ostream& (*manip)(std::ostream&)){
                manip(ss_);
                return *this;
            }


            private:
            LogLevel lv_;//本行级别
            std::ostringstream ss_; //本行内容缓冲
        };

    
}
//日志宏构造偶啊一个临时LOGLINE  LOGI<<"XXX"<<mx<<"mx" 不用谢std::endl
#define LOGD :: YM_SLAM :: LogLine(::YM_SLAM::LogLevel::Debug)
#define LOGI :: YM_SLAM :: LogLine(::YM_SLAM::LogLevel::Info)
#define LOGW :: YM_SLAM :: LogLine(::YM_SLAM::LogLevel::Warn)
#define LOGE :: YM_SLAM :: LogLine(::YM_SLAM::LogLevel::Error)


#endif