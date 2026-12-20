#include <cmath>
#include "R_vector2matrix.hpp"

namespace YM_SLAM
{

    /**
     * @brief 欧拉角（ZYX） -> 四元数
     * @param rx,ry,rz 单轴旋转角
     * @param quarter  输出四元数
     * @param u        旋转轴单位向量
    */
    void Rotation::get_quarter_vector(float rx,float ry,float rz,Vec3f u,Vec4f& quarter){
        u.normalize();
        const float cx = std::cos(rx);const float cy = std::cos(ry);const float cz = std::cos(rz);
        const float sx = std::sin(rx);const float sy = std::sin(ry);const float sz = std::sin(rz);
        float tmp = cz*cy + sz * sy* sx + cz*cx + cy*cx;
        //可能存在小精度差，后面改
        float theta_ = std::min(1.0f,std::max(-1.0f,(tmp-1.0f)/2.0f));
        float theta = std::acos(theta_);
        float half = theta / 2;
        const float s_half =  std::sin(half);const float c_half = std::cos(half);
        
        quarter<<u(0)*s_half,u(1)*s_half,u(2)*s_half,c_half;
        quarter.normalized();
    }
    /**
     * @brief 四元数 -> 旋转矩阵
     
     * @param quarter  输入四元数
     * @param R        输出旋转矩阵
    */
    void Rotation::Quarter2Matrix(Vec4f quarter,Mat33f& R){
        quarter =quarter.normalized();
        Vec3f v = quarter.head<3>();
        float v_norm = v.norm();
        float theta = 2*std::atan2(v_norm,quarter(3));
        if(v_norm < 1e-6f){
            R = Mat33f::Identity();
            return;
        }
        Vec3f n = v/v_norm;
        Vec3f r = theta*n;
        Mat33f K;

        K<< 0.0f,-n(2),n(1),
            n(2),0.0f,-n(0),
            -n(1),n(0),0.0f;
        Mat33f I = Mat33f::Identity();
        R = std::cos(theta)*I + (1 - std::cos(theta))*n*n.transpose()+std::sin(theta)*K;
    }
    /**
     * @brief 欧拉角（ZYX） -> 旋转矩阵
     * @param rx,ry,rz 单轴旋转角
     * @param R        输出旋转矩阵
     * @param u        旋转轴单位向量
    */
    void Rotation::get_Rotation_Matrix(float rx,float ry,float rz,Mat33f& R){
        const float cx = std::cos(rx);const float cy = std::cos(ry);const float cz = std::cos(rz);
        const float sx = std::sin(rx);const float sy = std::sin(ry);const float sz = std::sin(rz);
        R<<cz*cy,cz*sy*sx-sz*cx,cz*sy*cx+sz*sx,
           sz*cy,sz*sy*sx+cz*cx,sz*sy*cx-cz*sx,
           -sy,cy*sx,cy*cx;
    }
    /**
     * @brief 获取两个旋转之间的旋转
     * @param R1  上一个关键帧的旋转矩阵
     * @param R2  当前帧的旋转矩阵
     * @return    返回两个旋转之间的旋转角度
    */
    double Rotation::Angle(const Mat33& R1,const Mat33& R2){
        Mat33 R = R1 * R2.transpose();
        Vec3 sn(0.5*(R(2,1)-R(1,2)),0.5*(R(0,2)-R(2,0)),0.5*(R(1,0)-R(0,1)));
        double s = sn.norm();
        double c = 0.5*(R.trace()-1.0);
        double angle = std::atan2(s,c);
        return angle;
    }
    /**
     * @brief 将旋转矩阵转换为旋转向量
     * @param R  输入旋转矩阵
     * @return   返回旋转向量
    */
    Vec3 Rotation::Matrix2Vector(Mat33& R){
        Vec3 v(0.5*(R(2,1)-R(1,2)),0.5*(R(0,2)-R(2,0)),0.5*(R(1,0)-R(0,1)));
        double s = v.norm();
        double c = 0.5*(R.trace()-1.0);
        double theta = std::atan2(s,c);
        if(theta < 1e-8) return v; //theta -》 0 sin(theta) -》 0，v 也会趋近于 0
        
        //theta -》M_PI sin(theta) -》 0，v 也会趋近于 0，无法直接用 v/|v| * theta
        //用R+I = 2*n*n^T，求出旋转轴n，再乘上theta
        if(theta > M_PI){
            int k =0;
            double d[3] = {R(0,0)+1.0,R(1,1)+1.0,R(2,2)+1.0};
            //为了避免浮点噪声，先求解出较大的轴分量，在通过该分量求解出其他轴分两量
            if(d[1]>d[k]) k = 1;
            if(d[2]>d[k]) k = 2;

            const int i = (k+1)%3;
            const int j = (k+2)%3;
            Vec3 n = Vec3::Zero();
            n(k) = std::sqrt(std::max(0.0,d[k]/2.0));
            if(n(k) > 1e-8){
                n(i) = R(i,k)+R(k,i)/(4.0*n(k));
                n(j) = R(j,k)+R(k,j)/(4.0*n(k));
            }
            if(n.dot(v) < 0.0) n = -n;
            return theta*n;

        }
        return v * (theta/s);

    }
    /**
     * @brief 获取旋转矩阵
     * @param Rvector  轴角旋转向量
     * @param R  旋转矩阵输出
     * 
    */
    void Rotation::Vector2Matrix(Vec3 Rvector,Mat33& R){
        double theta = Rvector.norm();
        //轴角反对称 K = theta * n_H   nnt - I = n_Ht * n_H
        Mat33 K; 
        K<<0.0,-Rvector.z(),Rvector.y(),
            Rvector.z(),0.0,-Rvector.x(),
            -Rvector.y(),Rvector.x(),0.0;
        if (theta < 1e-8) {R = Eigen::Matrix3d::Identity() + K;return;};      // 小角度
        R = Eigen::Matrix3d::Identity()
            + (std::sin(theta)/theta) * K
            + ((1.0 - std::cos(theta))/(theta*theta)) * K * K;
    }
} // namespace YM_SLAM
