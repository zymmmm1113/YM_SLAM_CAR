#include "backen.hpp"

namespace YM_SLAM{
    void Backend::Backend_Init(double fx, double fy, double cx, double cy, double baseline){
        fx_ = fx;fy_ = fy;cx_ = cx;cy_ = cy;baseline_ = baseline;
        max_iter = Config::Get<int>("max_iter");
    }
    bool Backend::Local_PoseBA(std::map<int,FramePtr>& keyframes,
                    std::map<int,MapPointPtr>& mappoints,
                    int kf_begin,int kf_end
                    ){
        last_cost_ = 0.0;
        last_rows_ = 0;
        last_iters_ = 0;
        last_n_pose = 0;
        last_n_point = 0;

        //关键帧id是由next_kf_id自增的，可能存在不连续，但是H是连续的，所以需要一个映射
        //就比如说keyframes_有3,4,5,6,7,第一帧不参与作为世界原点
        //执行下面的for循环后，kf_ids = {4,5,6,7},kf_idx = {4:0,5:1,6:2,7:3}
        
        std::vector<int> kf_ids;  //关键帧id储存容器
        std::unordered_map<int,int> kf_idx; //需要关键帧id 在kf_ids中的索引
        
        for(int k = kf_begin+1;k<=kf_end;++k){
            //在设定范围内寻找需要的关键帧id，不存在就跳过
            auto it = keyframes.find(k);
            if(it == keyframes.end()) continue;
            kf_idx[k] = (int)kf_ids.size();
            kf_ids.push_back(k);
        }

        //只优化被关键帧看到大于两次的点，只看到1次，3个自由度只有两个方程约束
        std::vector<int> mp_ids; //地图点id储存容器
        std::unordered_map<int,int> mp_idx; //地图点id 在mp_ids中的索引
        mp_ids.reserve(mappoints.size());

        for(auto& kv:mappoints){
            const int mp_id = kv.first;         //指向地图点id
            const MapPointPtr& mp = kv.second;  //指向地图点的指针

            if(!mp || mp->bad) continue;
            if(!mp->Pw.allFinite()) continue;  //防止无解Nan

            //计算该点被几个关键帧看到
            int cnt = 0;
            for(auto& ob:mp->obs_l){
                const int kf_id = ob.first;
                if(kf_id >= kf_begin && kf_id <= kf_end) ++cnt;
            }
            if(cnt < 2) continue;
            mp_idx[mp_id] = (int)mp_ids.size();
            mp_ids.push_back(mp_id);
        }
        const int Np = (int)kf_ids.size();//位姿变量
        const int Mp = (int)mp_ids.size();//点变量

        if(Np < 1 || Mp < 10){
            LOGW << "Local_PoseBA: 变量过少: 位姿变量=" << Np << " 地图点变量=" << Mp;
            return false;
        }

        const int nT = 6*Np; //位姿变量个数
        const int nP = 3*Mp; //地图点变量个数
        const int n = nT + nP; //维度

        last_n_pose = Np;
        last_n_point = Mp;

        //备份
        std::vector<Mat33> R_temp(Np);
        std::vector<Vec3> t_temp(Mp);
        std::vector<Vec3> P_temp(Mp);

        for(int i = 0;i<Np;++i){
            const FramePtr& kf = keyframes.at(kf_ids[i]);
            R_temp[i] = kf->R;
            t_temp[i] = kf->t_cw;
        }
        for(int k = 0;k<Mp;++k){
            P_temp[k] = mappoints.at(mp_ids[k])->Pw;
        }
        //恢复现场
        auto rollback = [&](){
            for(int i = 0;i<Np;++i){
                FramePtr& kf = keyframes.at(kf_ids[i]);
                kf->R = R_temp[i];
                kf->t_cw = t_temp[i];
            }
            for(int k = 0;k<Mp;++k){
                mappoints.at(mp_ids[k])->Pw = P_temp[k];
            }
        };

        //高斯牛顿
        const double TH2 = 25.0; //Huber阈值
        const double lambda0 = 1e-3; //LM阻尼，需要与Ck数量级相同，要不然就成了放大器
        double prev_cost = std::numeric_limits<double>::max();
        for(int iter = 0;iter<max_iter;++iter){

            Eigen::MatrixXd H = Eigen::MatrixXd::Zero(n,n);
            Eigen::VectorXd b = Eigen::VectorXd::Zero(n);

            //本轮的残差平方和和实际累加的观测条数
            double cost = 0.0;
            int rows = 0;
            std::vector<int> nerr(Mp,0);//点的观测数
            for(int mi = 0;mi<Mp;++mi){
                MapPointPtr& mp = mappoints.at(mp_ids[mi]);
                const Vec3 Pw = mp->Pw;
                const int pcol = nT + 3 * mi;    //mi地图点对应的列

                int dpg_ = 0;
                //遍历这个点所有的左目观测
                for(auto& ob : mp->obs_l){
                    const int kid = ob.first; //观测到它的关键帧号
                    const cv::Point2f& z = ob.second; //在该帧上的观测(u,v)

                    auto it = kf_idx.find(kid);
                    if(it == kf_idx.end()) continue; //如果该帧不在优化集跳过

                    const int ti = it -> second;     //该帧在kf_ids里的下标
                    const int tcol = 6*ti;           //该帧位姿在H里的起始

                    FramePtr& kf = keyframes.at(kid);
                    const Vec3 Pc = kf->R*Pw + kf->t_cw; // 世界->相机
                    if(Pc.z() < 0.1) continue;

                    const double iz = 1.0/Pc.z();  //inv_Z
                    const double iz2 = iz * iz;

                    Eigen::Vector2d r(fx_*Pc.x()*iz+cx_ - z.x,
                                    fy_*Pc.y()*iz+cy_ - z.y);
                    
                    const double e2 = r.squaredNorm();
                    /*
                    if(iter == 0 && e2 >400.0 && dpg_++ < 10){
                        LOGI<<"mp_id:"<<mp_ids[mi]<<" obs:"<<ob.first<<" e2:"<<e2
                        <<" z="<<Pc.z();
                    }
                    */
                    if(e2 > 400.0){
                        continue;
                    }
                
                    cost += (e2<=TH2)?e2:(2.0*std::sqrt(TH2*e2));

                    //Huber降权，大残差降权而不是丢弃
                    const double w = (e2 <= TH2) ? 1.0 : std::sqrt(TH2 / e2);

                    //像素对相机系坐标的导数
                    Eigen::Matrix<double,2,3> depc;
                    depc << fx_ * iz,0.0,-fx_*Pc.x()*iz2,
                            0.0,fy_*iz,-fy_*Pc.y()*iz2;
                    //反对称
                    Mat33 pch;
                    pch << 0.0 , -Pc.z() , Pc.y(),
                           Pc.z() , 0.0 , -Pc.x(),
                           -Pc.y() , Pc.x() , 0.0;

                    //左乘扰动
                    Eigen::Matrix<double,3,6> dpcl;
                    dpcl.block<3,3>(0,0) = Mat33::Identity();
                    dpcl.block<3,3>(0,3) = -pch;

                    //位姿雅可比
                    const Eigen::Matrix<double,2,6> JT = depc * dpcl;
                    //点雅可比
                    const Eigen::Matrix<double,2,3> JP = depc * kf->R;

                    H.block<6,6>(tcol,tcol).noalias() += w*(JT.transpose() * JT);
                    H.block<6,3>(tcol,pcol).noalias() += w*(JT.transpose() * JP);
                    H.block<3,6>(pcol,tcol).noalias() += w*(JP.transpose() * JT);
                    H.block<3,3>(pcol,pcol).noalias() += w*(JP.transpose() * JP);
                    
                    b.segment<6>(tcol).noalias() -= w*(JT.transpose() * r);
                    b.segment<3>(pcol).noalias() -= w*(JP.transpose() * r);

                    ++rows;
                    ++nerr[mi];
                }
            }
            last_cost_ = cost;
            last_rows_ = rows;
            last_iters_ = iter + 1;
            if(iter > 0 &&
               std::abs(prev_cost - cost) < 1e-4 * std::max(prev_cost, 1.0)){
                LOGI << "BA 收敛 迭代轮" << iter << " cost=" << cost;
                return true;
            }
            prev_cost = cost;
            
            if(rows < 20){
                LOGW << "观测过少，只有"<<rows<<"观测";
                rollback();
                return false;
            }

            //Schur消元
            //H 分块
            //Bm = H[0:nT,0:nT]
            //E  = H[0:nT,nT:n]
            //C  = H[nT:n,nT:n]
            //v  = b[0:nT]
            //w  = b[nT:n]
            const Eigen::MatrixXd Bm = H.topLeftCorner(nT,nT);
            const Eigen::MatrixXd E  = H.topRightCorner(nT,nP);
            const Eigen::MatrixXd C  = H.bottomRightCorner(nP,nP);
            const Eigen::VectorXd v  = b.head(nT);
            const Eigen::VectorXd w  = b.tail(nP);

            Eigen::MatrixXd Cinv = Eigen::MatrixXd::Zero(nP,nP);
            for(int k = 0;k<Mp;++k){
                if(nerr[k] < 2)continue;

                Eigen::Matrix3d Ck = C.block<3,3>(3*k,3*k);
                const double dk = lambda0 * Ck.diagonal().maxCoeff();
                Ck.diagonal().array() += (dk > 1e-6 ? dk : 1e-6);//家阻尼防奇异
                if(std::abs(Ck.determinant()) < 1e-9){
                    //LOGW<<"BA:qiyi at point"<<k;
                    //rollback();
                    //return false
                    continue;
                }
                Cinv.block<3,3>(3*k,3*k) = Ck.inverse();
            }
            Eigen::MatrixXd ECinv(nT,nP);
            for(int k = 0;k<Mp;++k){
                ECinv.middleCols<3>(3*k) = 
                    E.middleCols<3>(3*k) * Cinv.block<3,3>(3*k,3*k);
            }
            //S = Bm - E·C⁻¹·Eᵀ（nT × nT）
            Eigen::MatrixXd S = Bm - ECinv * E.transpose();
            S.diagonal().array() += lambda0 * S.diagonal().maxCoeff();//阻尼
            Eigen::VectorXd vecw = v-ECinv*w;

            //位姿增量
            Eigen::VectorXd dxT;
            if(!LDLT_Solve(S,vecw,dxT)){
                LOGW<<"BA LDLT:FAILED";
                rollback();
                return false;
            }
            if(!dxT.allFinite()){
                LOGW<<"BA dxT nan";
                rollback();
                return false;
            }

            //点增量
            const Eigen::VectorXd dxP = Cinv * (w - E.transpose() * dxT);
            if(!dxP.allFinite()){
                LOGW<<"BA dxP all nan";
                rollback();
                return false;
            }
            //更新
            for(int i = 0;i<Np;++i){
                FramePtr& kf = keyframes.at(kf_ids[i]);

                Mat33 dR;
                Rotation::Vector2Matrix(dxT.segment<3>(6*i+3),dR);
                Vec3 dt = dxT.segment<3>(6*i);

                kf->t_cw = dR*kf->t_cw + dt;
                kf->R = dR * kf->R;

            }
            for(int k = 0;k<Mp;++k){
                mappoints.at(mp_ids[k]) -> Pw += dxP.segment<3>(3*k);
            }

            const double step = dxT.norm() + dxP.norm();
            LOGI<< "BA 迭代轮"<<iter
                     << " 观测"<<rows
                     << " 位姿变量" <<Np<< " 地图点变量="<<Mp
                     << " cost="<<cost
                     << " |位姿增量|="<<dxT.norm()
                     << " |地图点增量|="<<dxP.norm();

            if(step < 1e-6) break;

        }
        return true;
    }

    bool Backend::LDLT_Solve(Eigen::MatrixXd H,Eigen::VectorXd b,Eigen::VectorXd& x){
        const int n = (int)H.rows();
    if(H.cols() != n || b.size() != n) return false;
    if(n <= 0) return false;

    // L : n×n 单位下三角，初始化为单位阵
    // D : n×1 对角元素
    Eigen::MatrixXd L = Eigen::MatrixXd::Identity(n, n);
    Eigen::VectorXd D = Eigen::VectorXd::Zero(n);

    for(int j = 0; j < n; ++j){
        
        double dj = H(j,j);
        for(int k = 0; k < j; ++k)
            dj -= L(j,k) * L(j,k) * D(k);
        D(j) = dj;

        //奇异检查：对角元接近 0 说明矩阵不满秩
        if(std::abs(D(j)) < 1e-12) return false;

        
        for(int i = j + 1; i < n; ++i){
            double s = H(i,j);
            for(int k = 0; k < j; ++k)
                s -= L(i,k) * L(j,k) * D(k);
            L(i,j) = s / D(j);
        }
    }

    //y
    Eigen::VectorXd y = Eigen::VectorXd::Zero(n);
    for(int i = 0; i < n; ++i){
        double s = b(i);
        for(int k = 0; k < i; ++k)
            s -= L(i,k) * y(k);          // L 的对角是 1，所以 y(i) = s / 1
        y(i) = s;
    }

    //z
    Eigen::VectorXd z(n);
    for(int i = 0; i < n; ++i)
        z(i) = y(i) / D(i);

    //x
    x = Eigen::VectorXd::Zero(n);
    for(int i = n - 1; i >= 0; --i){
        double s = z(i);
        for(int k = i + 1; k < n; ++k)
            s -= L(k,i) * x(k);
        x(i) = s;
    }

    return true;
    }
}