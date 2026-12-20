#include "track.hpp"

namespace YM_SLAM{
    /**
     * @brief 初始化
     * @note Window            LK窗口
     *       max_Interations   最大迭代次数
     *       ex_threshold      增量收敛阈值
     *       MinEig            Shi_Tomashi阈值
    */
    void Track::Track_Init(){
        Window = Config::Get<int>("Window");
        max_Iterations = Config::Get<int>("max_Interations");
        ex_threshold = Config::Get<float>("ex_threshold");
        MinEig = Config::Get<float>("MinEig");
    }
    /**
     * @brief 双线性插值+梯度采样
     * @param src      采样图像
     * @param x,y      采样点
     * @param v,gx,gy  输出像素值，x方向梯度y方向梯度
    */
    bool Track::bilinear_interput(const cv::Mat& src,float x,float y,float& v,float& gx,float& gy)const{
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
        //x方向梯度
        gx =(1 - dy)*(p10-p00)+(dy)*(p11-p01);
        gy =(1 - dx)*(p01-p00)+(dx)*(p11-p10);

        return true;
        
    }
    /**
     * @brief 光流
     * @param last_frame,current_frame      上一帧、下一帧采样图像
     * @param pt                            上一帧采样点
     * @param d                             下一帧采样点
    */
    bool Track::LK(const cv::Mat& Last_Frame,const cv::Mat& current_frame,
                    const cv::Point2f pt,cv::Point2f& d) {
        const int half_window = Window/2;
        const int area = Window * Window;

        //gauss_newton
        for(int it = 0;it < max_Iterations;++it){
            //1.构造方阵确保可逆
            //
            float A00 = 0.0f,A01 = 0.0f,A11 = 0.0f;
            float b0 = 0.0f , b1 = 0.0f;
            int n = 0;
            
            for(int dy = -half_window;dy<=half_window;dy++){
                for(int dx = -half_window;dx<=half_window;dx++){
                    float t = 0.0f,_ = 0.0f;
                    if(!bilinear_interput(Last_Frame,pt.x+dx,pt.y+dy,t,_,_))return false;
                    float i = 0.0f,ix = 0.0f,iy = 0.0f;
                    if(!bilinear_interput(current_frame,pt.x+d.x+dx,pt.y+d.y+dy,i,ix,iy))return false;
                    //残差
                    const float b_ = t-i;
                    A00 += ix*ix;A01 += ix*iy;A11 += iy*iy;
                    b0 += ix*b_ ;b1 += iy*b_;
                    ++n; 
                }
            }
            if(n<area/2)return false;//确保采样足够有效像素
            Mat22f A;//A^T*A
            A << A00,A01,A01,A11;
            Vec2f b(b0,b1);//A^T*b

            // Shi-Tomasi 判据：λmin 太小说明是边缘/平坦区，正规方程病态
            const Eigen::Vector2f ev = A.selfadjointView<Eigen::Lower>().eigenvalues();
            if(ev(0) / static_cast<float>(n) < MinEig){
                return false;
            }
            //正规方程
            Eigen::LDLT<Eigen::Matrix2f> ldlt(A);
            if(ldlt.info() != Eigen::Success)return false;

            const Eigen::Vector2f delta = ldlt.solve(b);

            d.x += delta(0);//u
            d.y += delta(1);//v
            if(delta.squaredNorm()<ex_threshold*ex_threshold)break;//收敛跳过
        }
        return true;
    }
}