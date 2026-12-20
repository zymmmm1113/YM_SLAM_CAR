#include "stereo.hpp"

namespace YM_SLAM{
    void Stereo::Stereo_Init(Mat33f K1,Mat33f K2,Mat33f R_,Vec3f T){
        left_K = K1;
        right_K = K2;
        R = R_;
        Translation = T;
        kernel_SAD = Config::Get<int>("kernel_SAD");
        search_range = Config::Get<int>("search_range");
        fanduichen<<0,Translation(2),-Translation(1),
                    -Translation(2),0,Translation(0),
                    Translation(1),-Translation(0),0;

        E = fanduichen * R;

        K_r_final = (right_K.transpose()).inverse();
        K_l_final = left_K.inverse();
        
    }
    /**
     * @brief 双线性插值
     * @param src      采样图像
     * @param x,y      采样点
     * @param v 输出像素值，
    */
    bool Stereo::bilinear_interput(const cv::Mat&src,float x,float y,float& v){
        int rows = src.rows, cols = src.cols;
        // 边界处理：若超出边界，返回黑色（类似 BORDER_CONSTANT）
        if (x < 0 || x >= cols-1 || y < 0 || y >= rows-1) {
            return false;
        }

        int x0 = static_cast<int>(x);
        int y0 = static_cast<int>(y);
        int x1 = x0 + 1;
        int y1 = y0 + 1;
        float dx = x - x0;
        float dy = y - y0;

        // 获取四个角点像素
        float p00 = src.at<float>(y0, x0);
        float p10 = src.at<float>(y0, x1);
        float p01 = src.at<float>(y1, x0);
        float p11 = src.at<float>(y1, x1);

        // 双线性插值
        float v0 = (1 - dx) * p00 + dx * p10;
        float v1 = (1 - dx) * p01 + dx * p11;
        v = (1 - dy) * v0 + dy * v1;
        return true;        // 缺失会让函数返回未定义值，调用方误判失败
    }
    /**
     * @brief 极线约束
     * @param left_img 左相机
     * @param left_pt  需要找到对应右相机点的左相机点
     * @param right_pt 找到的右相机点
     * @note  需要传入已经经过畸变校正过后的图像
    */
    bool Stereo::SAD(const cv::Mat& left_img,const cv::Mat& right_img,const cv::Point2i left_pt,cv::Point2i& right_pt){
        int half = kernel_SAD / 2;
        int img_w = left_img.cols;
        int img_h = right_img.rows;

        if(left_pt.x-half < 0 || left_pt.x + half >= img_w ||
            left_pt.y -half < 0 || left_pt.y + half >= img_h){
                right_pt = cv::Point2i(-1,-1);
                return false;
        }
        cv::Mat temp = left_img(cv::Rect(left_pt.x-half,left_pt.y-half,kernel_SAD,kernel_SAD));
        double best_score = std::numeric_limits<double>::max();
        cv::Point2i best_pt(-1,-1);

        
        int start_x = std::max(0,left_pt.x-search_range);
        // 校正后右图的对应点一定在左图点的“左边”，不能双向搜，
        // 否则很容易匹配到左边去找不到而锚到右侧错误位置
        int end_x = std::min(left_pt.x, img_w-kernel_SAD);

        for(int xr = start_x;xr<=end_x;++xr){
            cv::Mat block_ = right_img(cv::Rect(xr,left_pt.y-half,kernel_SAD,kernel_SAD));
            cv::Mat diff;
            cv::absdiff(temp,block_,diff);//逐元素求差
            double cost = cv::sum(diff)[0];
            if(cost<best_score){
                best_score = cost;
                best_pt = cv::Point2i(xr,left_pt.y);
            }
        }
        right_pt = best_pt;
        return true;
    }

    bool Stereo::get_depth(const cv::Point2d left_pt,cv::Point2i right_pt,float& depth){
        float f_l = left_K(0,0),f_r = right_K(0,0);
        float cx_l = left_K(0,2),cy_l = left_K(1,2),cx_r = right_K(2,0),cy_r = right_K(2,1);
        //相机坐标系
        float xp_l = left_pt.x - cx_l;
        float xp_r = right_pt.x - cx_r;
        float disparity = xp_l-xp_r;
        if (disparity < 0) disparity = - disparity;
        depth = (Translation(0)*f_l*f_r) / (xp_l*f_r-xp_r*f_l);
        return true;
    }
}