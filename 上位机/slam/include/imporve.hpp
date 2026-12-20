#ifndef __IMPORVE_T_H__
#define __IMPORVE_T_H__
#include "config.hpp"
#include "common.hpp"
#include "R_vector2matrix.hpp"
namespace YM_SLAM{
    class Imporve_T{
        public:
        void Imporve_T_init(Mat33& K);
        bool PnP(const std::vector<Vec3f>& Pw,
                const std::vector<cv::Point2f>& uv,
                Mat33& R,Vec3& T);
        void SVD_jacobi_f(Eigen::Matrix<double,12,12>& ATA,
                          Eigen::Matrix<double,12,12>& V,
                          Eigen::Matrix<double,12,1>&  d);
        bool Jacobi_imporve(const std::vector<Vec3f>& Pw,
                const std::vector<cv::Point2f>& uv,Mat33& R,Vec3& t,Vec6& se3);
        static bool LDLT(Mat66 H,Eigen::Matrix<double,6,1> b,Eigen::Matrix<double,6,1>& result);
        static void Vector2Matrix(Vec3 Rvector,Mat33& R);
        private:
        int iterations;
        Rotation rotation_;
        double fx,fy,cx,cy;
    };

}

#endif