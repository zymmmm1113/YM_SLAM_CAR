//统一加载和访问SLAM系统的参数,包括内参特征提取参数，优化器参数，系统开关

#pragma once
#ifndef SLAM_CONFIG_H
#define SLAM_CONFIG_H
#include "common.hpp"
#include <opencv2/core/eigen.hpp>  // cv2eigen: 实现 cv::Mat <-> Eigen 互转
#include <sstream>

namespace YM_SLAM{
    class Config{
        private:
        static std::shared_ptr<Config> config_;
        cv::FileStorage file_;
        Config(){}

        
        static cv::FileNode findNode(const std::string &key){
            static cv::FileNode empty_node;
            if(config_ == nullptr || !config_->file_.isOpened()){
                LOGE << "Config not initialized, call Config::SetParameterFile() first";
                return empty_node;
            }
            cv::FileNode node = Config::config_->file_.root();
            std::stringstream ss(key);
            std::string part;
            while (std::getline(ss, part, '.')) {
                node = node[part];
                if (node.empty()) break;
            }
            return node;
        }

        public:
        ~Config();//释放Config对象占用的资源,具体实现中会调用file.release关闭配置文件

        static bool SetParameterFile(const std::string &filename);

        template<typename T>
        static T Get(const std::string &key){
            return T(findNode(key));
        }

        // 读取 Eigen 矩阵：FileStorage 不能直接存取 Eigen，
        // 先读出 cv::Mat，再用 cv2eigen 转换为 Eigen 矩阵。
        // 用法：Mat44 K = Config::GetEigen<Mat44>("camera.K");
        template<typename Derived>
        static Derived GetEigen(const std::string &key){
            cv::Mat m;
            findNode(key) >> m;
            Derived e;
            cv::cv2eigen(m, e);
            return e;
        }
    };
}

#endif