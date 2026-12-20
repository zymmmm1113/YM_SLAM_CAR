#ifndef __BACKEN_H__
#define __BACKEN_H__
#include <map>
#include <vector>
#include "common.hpp"
#include "config.hpp"
#include "frame.hpp"
#include "mappoint.hpp"
#include "R_vector2matrix.hpp"
#include "imporve.hpp"

namespace YM_SLAM{
    struct Edge{
        //一条观测一个残差作为边
        int kf_;
    };
    class Backend{
        public:
        void Backend_Init(double fx, double fy, double cx, double cy, double baseline);
        //局部关键帧间的优化，6DOF位姿+3DOF地图点，相比Impovrve多了个对地图点的偏导，最后的雅可比就是[J_T,J_Pw]2*9
        bool Local_PoseBA(std::map<int,FramePtr>& keyframes,
                    std::map<int,MapPointPtr>& mappoints,
                    int kf_begin,int kf_end
                    );
        double last_cost() const {return last_cost_;}
        int last_rows() const {return last_rows_;}
        
        int last_iters() const {return last_iters_;}
        
        private:
        static bool LDLT_Solve(Eigen::MatrixXd H,
                               Eigen::VectorXd b,
                               Eigen::VectorXd& x);
        double fx_,fy_,cx_,cy_,baseline_;
        double last_cost_ = 0.0; //总代价
        int  last_rows_ = 0;     //观测条数，一条观测代表该地图点在一个关键帧的一次重投影,
        int last_iters_ = 0;     //实际迭代次数
        int last_n_pose = 0;     //位姿变量个数
        int last_n_point = 0;    //地图点变量个数
        Rotation rotation_;
        int max_iter = 10;
        
    };
}

#endif