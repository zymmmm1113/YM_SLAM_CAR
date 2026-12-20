#include "stereo_rect.hpp"

namespace YM_SLAM{
    void Stereo_Rect::Stereo_Rect_Init(Mat33f& K_new,float& baseline){
        K1 = Config::GetEigen<Mat33f>("K1");
        K2 = Config::GetEigen<Mat33f>("K2");
        T = Config::GetEigen<Vec3f>("T");
        D1 = Config::GetEigen<Vec5>("D1");
        D2 = Config::GetEigen<Vec5>("D2");
        //左变右  C2 = R * C1 + T matlab中表示相机一变换到相机二坐标系下的坐标点
        R = Config::GetEigen<Mat33f>("R");
        width_ = Config::Get<int>("width");
        height_ = Config::Get<int>("height");
        //相机2中心在相机1坐标系下，这里是指将C2变换到校正系下
        Vec3f C2 = R.transpose() * (-T);

        Vec3f e1 = C2.normalized();//x轴
        //右系
        Vec3f z1(0.0f,0.0f,1.0f);
        //左系下右相机光轴的方向向量
        Vec3f z2 = R.transpose() * z1;

        Vec3f e3 = (z1+z2).normalized();

        Vec3f e2 = (e3.cross(e1)).normalized();

        e3 = e1.cross(e2);//两光轴不是绝对平行的，相加被带偏，重新正交
        //C1为原点  左坐标系->校正系
        R_rect << e1.transpose(),e2.transpose(),e3.transpose();

        //内参更改
        const float f = 0.25*(K1(0,0)+K1(1,1)+K2(0,0)+K2(1,1));
        K_new << f,0.0f,0.5f*(width_-1),
                0.0f,f,0.5f*(height_-1),
                0.0f,0.0f,1.0f;
        K_new_ = K_new;
        Vec3f t2 = R_rect * C2;//mm

        baseline = std::abs(t2(0));    
    }
    void Stereo_Rect::Build_map(){
        map1.create(height_,width_,CV_32FC2);
        map2.create(height_,width_,CV_32FC2);
        
        const float f = K_new_(0,0);
        const float cx = K_new_(0,2);
        const float cy = K_new_(1,2);

        for (int v = 0;v<height_;v++){
            //行指针
            cv::Vec2f* m1 = map1.ptr<cv::Vec2f>(v);
            cv::Vec2f* m2 = map2.ptr<cv::Vec2f>(v);
            for(int u = 0;u<width_;++u){
                //校正系上的点转化会原坐标系进行畸变校正
                const Vec3f pt((u-cx)/f,(v-cy)/f,1.0);
                const Vec3f pt_l = R_rect.transpose() * pt;
                const Vec3f pt_r = R* pt_l;
                Vec2f uv1,uv2;
                Undistort(pt_l,K1,D1,uv1);
                Undistort(pt_r,K2,D2,uv2);

                m1[u] = cv::Vec2f(uv1.x(),uv1.y());
                m2[u] = cv::Vec2f(uv2.x(),uv2.y());
            }
        }

    }
    void Stereo_Rect::Undistort(const Vec3f& p,const Mat33f& K,const Vec5& D,
                        Vec2f& out) const{
        const float x = p.x() / p.z();
        const float y = p.y() / p.z();
        const float r2 = x*x + y*y;

        const float k1 = D(0), k2 = D(1), p1 = D(2), p2 = D(3), k3 = D(4);
        const float rad = 1.f + k1*r2 + k2*r2*r2 + k3*r2*r2*r2;

        const float xd = x*rad + 2.f*p1*x*y + p2*(r2 + 2.f*x*x);
        const float yd = y*rad + p1*(r2 + 2.f*y*y) + 2.f*p2*x*y;

        out = Vec2f(K(0,0)*xd + K(0,2),
                    K(1,1)*yd + K(1,2));
    }
    /**
     * @brief 快速 remap（行指针 + 内联双线性）
     * @param id  1=左 2=右
     * @param cn  通道数
     */
    void Stereo_Rect::Remap_Fast(const cv::Mat& src,cv::Mat& dst,int id,int cn) const {
        const cv::Mat& map = (id == 1) ? map1 : map2;
        // 输出类型必须按参数 cn 建，不能用 src.type()：
        // src 是 3 通道而 cn=1 时会建出 3 通道图，只写第 0 通道，剩下两字节是垃圾
        dst.create(src.size(), CV_MAKETYPE(src.depth(), cn));

        const int w = src.cols, hh = src.rows;

        for (int v = 0; v < hh; ++v) {
            const cv::Vec2f* m = map.ptr<cv::Vec2f>(v);
            uchar* drow = dst.ptr<uchar>(v);

            for (int u = 0; u < w; ++u) {
                const float x = m[u][0], y = m[u][1];
                const int x0 = static_cast<int>(x);
                const int y0 = static_cast<int>(y);

                if (x0 < 0 || y0 < 0 || x0 >= w - 1 || y0 >= hh - 1) {
                    std::memset(drow + u*cn, 0, cn);       //黑边
                    continue;
                }

                const float ax = x - x0, ay = y - y0;
                const uchar* r0 = src.ptr<uchar>(y0)     + x0*cn;
                const uchar* r1 = src.ptr<uchar>(y0 + 1) + x0*cn;
                uchar* d = drow + u*cn;

                for (int c = 0; c < cn; ++c) {
                    const float v00 = r0[c],      v10 = r0[c + cn];//左1左二
                    const float v01 = r1[c],      v11 = r1[c + cn];
                    const float top = v00 + ax*(v10 - v00);
                    const float bot = v01 + ax*(v11 - v01);
                    d[c] = static_cast<uchar>(top + ay*(bot - top) + 0.5f);
                }
            }
        }
    }
    
}