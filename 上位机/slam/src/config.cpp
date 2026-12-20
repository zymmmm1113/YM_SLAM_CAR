#include "config.hpp"

namespace YM_SLAM{
    bool Config::SetParameterFile(const std::string &filename){
        if(config_ == nullptr) config_ = std::shared_ptr<Config>(new Config);
        try {
            config_->file_ = cv::FileStorage(filename.c_str(), cv::FileStorage::READ);
        } catch (const cv::Exception &e) {
            LOGE << "parameter file " << filename << " parse error: " << e.what();
            return false;
        }
        if (config_->file_.isOpened() == false) {
            LOGE << "parameter file " << filename << " does not exist.";
            config_->file_.release();
            return false;
        }
        return true;
    }
    Config::~Config() {
        if (file_.isOpened())
            file_.release();
    }

    std::shared_ptr<Config> Config::config_ = nullptr;
}