#include "imporve.hpp"

namespace YM_SLAM{
    void Imporve_T::Imporve_T_init(Mat33& K){
        fx = K(0,0);fy = K(1,1);cx = K(0,2);cy = K(1,2);
        iterations = Config::Get<int>("Jacobi_iter");
    }
    bool Imporve_T::PnP(const std::vector<Vec3f>& Pw,
                const std::vector<cv::Point2f>& uv,
                Mat33& R,Vec3& T){
        if(Pw.size() != uv.size() || Pw.size() < 6){
            return false;
        }
        Eigen::Matrix<double,Eigen::Dynamic,12> A(2*Pw.size(),12);
        //构造A
        for(int i = 0;i<Pw.size();i++){
            double X = Pw[i].x(),Y = Pw[i].y(),Z = Pw[i].z();
            double x = (uv[i].x-cx)/fx;
            double y = (uv[i].y-cy)/fy;

            

            A.row(2*i) << X,Y,Z,1,0,0,0,0,-x*X,-x*Y,-x*Z,-x;
            A.row(2*i+1) << 0,0,0,0,X,Y,Z,1,-y*X,-y*Y,-y*Z,-y;
        }

        Eigen::Matrix<double,12,12> ATA = A.transpose() * A;

        Eigen::Matrix<double,12,12> V;
        Eigen::Matrix<double,12,1>  d;
        SVD_jacobi_f(ATA, V, d);

        int imin = 0, imax = 0;
        for(int i = 1;i<12;++i){
            if(d(i) < d(imin)) imin = i;
            if(d(i) > d(imax)) imax = i;
        }
        // 判据方向：dmin/dmax 越接近 0 越健康（说明 A 确实有零空间）；
        // 接近 1 才说明 A 满秩、根本没有零空间（对应点错乱或完全共面）。
        // 之前写成 1e-10 是反的，会把所有正常数据判死。
        if(d(imin) > 1e-2*d(imax)){
            LOGW << "PnP 不健康: dmin=" << d(imin)
                         << " dmax=" << d(imax)
                         << " ratio=" << (d(imin)/(d(imax) + 1e-30));
            return false;
        }

        const Eigen::Matrix<double,12,1> p = V.col(imin);   //最小特征值对应的特征向量

        Mat34 sT34;
        sT34 << p(0), p(1), p(2),  p(3),
                p(4), p(5), p(6),  p(7),
                p(8), p(9), p(10), p(11);
        
        Mat33 R33 = sT34.leftCols<3>();
        double det = R33.determinant();
        if(det<0.0){
            sT34 = -sT34;
            R33 = -R33;
            det = -det;
        }
        if(det<1e-12){
            LOGW << "PnP small det: det=" << det
                         << " dmin=" << d(imin) << " dmax=" << d(imax);
            return false;
        }
        //归一化
        double s = std::cbrt(det);//行列式
        if(s < 1e-8){
            LOGW << "PnP tiny scale: s=" << s << " det=" << det;
            return false;
        }
        R33 /= s;
        Eigen::Vector3d t = sT34.col(3)/s;
        
        sT34 /= s;//归一化
        {
            static int dbg = 0;
            if (dbg++ < 4){
                double zmin = 1e9, zmax = -1e9, xmin = 1e9, xmax = -1e9, ymin = 1e9, ymax = -1e9;
                for (const auto& q : Pw) {
                    zmin = std::min(zmin,(double)q.z()); zmax = std::max(zmax,(double)q.z());
                    xmin = std::min(xmin,(double)q.x()); xmax = std::max(xmax,(double)q.x());
                    ymin = std::min(ymin,(double)q.y()); ymax = std::max(ymax,(double)q.y());
                }
                LOGI << "PnP ok: n=" << Pw.size() << " det=" << det << " s=" << s
                          << "  X[" << xmin << "," << xmax << "]"
                          << "  Y[" << ymin << "," << ymax << "]"
                          << "  Z[" << zmin << "," << zmax << "]"
                          << "  |t|=" << sT34.col(3).norm();
            }
        }
        
        //确保R正交，newton极分解
        for(int it = 0;it<20;++it){
            const Eigen::Matrix3d next = 0.5 * (R33 + R33.inverse().transpose());
            if ((next - R33).norm() < 1e-12) { R33 = next; break; }
            R33 = next;
        }

        if(!R33.allFinite() || !sT34.allFinite()) return false;   // ★ 不输出 NaN

        R = R33;
        T = sT34.col(3);
        return true;
    }
    void Imporve_T::SVD_jacobi_f(Eigen::Matrix<double,12,12>& ATA,
                                 Eigen::Matrix<double,12,12>& V,
                                 Eigen::Matrix<double,12,1>&  d){
            
            V.setIdentity();   
            for(int sweep = 0;sweep < 60;++sweep){
                double off = 0.0;//矩阵偏离对角矩阵程度，对称矩阵只计算上三角即可
                for(int p = 0;p<12;++p){
                    for(int q = p+1;q<12;++q){
                        off += ATA(p,q)*ATA(p,q);
                    }
                }
                if(off<1e-26) break;

                for(int p = 0 ; p<12;p++){
                    for(int q = p+1;q<12;++q){
                        if(std::abs(ATA(p,q)) < 1e-30) continue;   // 已是 0，无需旋转

                        //找到旋转为对角矩阵的角度
                        const double theta = (ATA(q,q)-ATA(p,p))/(2.0*ATA(p,q));
                        const double a = (theta >= 0.0) ? 1.0 : -1.0;
                        const double t = a/(std::abs(theta)+(std::sqrt(1+theta*theta)));
                        const double c = 1.0/(std::sqrt(1+t*t));
                        const double s = t * c;

                        //旋转
                        //右乘J
                        for(int k = 0;k<12;k++){
                            const double l = ATA(k,p),r = ATA(k,q);
                            ATA(k,p) = c*l-s*r;
                            ATA(k,q) = s*l+c*r;
                        }
                        //左乘J^T
                        for(int k = 0;k<12;k++){
                            const double l = ATA(p,k),r = ATA(q,k);
                            ATA(p,k) = c*l - s*r;
                            ATA(q,k) = s*l + c*r;
                        }
                        // =V*J
                        for(int k = 0;k<12;k++){
                            const double l = V(k,p),r = V(k,q);
                            V(k,p) = c*l - s*r;
                            V(k,q) = s*l + c*r;
                        }
                    }
                }
            }
            for(int i = 0;i<12;++i) d(i) = ATA(i,i);//特征值
            
        }

    bool Imporve_T::Jacobi_imporve(const std::vector<Vec3f>& Pw,
            const std::vector<cv::Point2f>& uv,Mat33& R,Vec3& t,Vec6& se3){
        if(Pw.size() != uv.size()||Pw.size()<4) return false;
        
        Mat33 Rd = R;
        Vec3 td   = t;

        for(int it=0;it<iterations;++it){
            Mat66 H = Mat66::Zero();
            Eigen::Matrix<double,6,1> b = Eigen::Matrix<double,6,1>::Zero();
            int n = 0;
            double cost = 0.0;
            for(size_t j = 0;j<Pw.size();j++){
                Vec3 Pc = Rd*Pw[j].cast<double>()+td;
                if(Pc.z()<0.1) continue;
                const double invZ = 1.0/Pc.z();
                const Eigen::Matrix<double,2,1> err(fx*Pc.x()*invZ + cx - uv[j].x,
                                fy*Pc.y()*invZ + cy - uv[j].y);

                // Huber 降权：只有第一轮全权，之后误差大就减权而不是直接丢弃。
                // 直接丢的话，DLT 初值不准 → 第一轮更新后一个内点都不剩 → GN 必失败。
                const double e2 = err.squaredNorm();
                const double wgt = (it == 0 || e2 <= 25.0) ? 1.0 : std::sqrt(25.0/e2);

                cost += e2;

                Eigen::Matrix<double,2,3> depc;
                depc<<fx*invZ , 0.0, -fx*Pc.x()*invZ*invZ,
                        0.0, fy*invZ,-fy*Pc.y()*invZ*invZ;
                
                Mat33 pc_h;
                pc_h<<0.0,-Pc.z(),Pc.y(),
                        Pc.z(),0.0,-Pc.x(),
                        -Pc.y(),Pc.x(),0.0;
                
                Eigen::Matrix<double,3,6> dpcl;
                dpcl.block<3,3>(0,0) = Mat33::Identity();
                dpcl.block<3,3>(0,3) = -pc_h;

                Eigen::Matrix<double,2,6> J = depc * dpcl;
                //noalias:左边H和右边惩罚表示里的所有矩阵内存不重叠，省去拷贝提速
                H.noalias() += (wgt * J.transpose()) * J;
                b.noalias() -= (wgt * J.transpose()) * err;
                ++n;


            }
            if(n<4){
                LOGW << "GN not enough inliers: n=" << n
                             << " of " << Pw.size() << " at it=" << it;
                return false;
            }
            // 相对阻尼：H 的对角在 1e6 量级（fx~956, invZ~1），
            // 加绝对 1e-6 等于完全没阻尼，病态时一步就飞出去
            const double lam = 1e-4 * H.diagonal().maxCoeff();
            H.diagonal().array() += lam;

            Eigen::Matrix<double,6,1> result;
            if(!LDLT(H,b,result)){
                LOGW << "GN LDLT failed at it=" << it
                             << " Hdiag_max=" << H.diagonal().maxCoeff();
                return false;
            }
            if(!result.allFinite()) return false;                  // ★

            // 限步：se3 的一阶近似只在增量小时有效，步长过大直接发散
            if(result.norm() > 0.5)
                result *= 0.5 / result.norm();

            Mat33 dR;
            //雅可比迭代出来的是轴角 -> 因为使用了李代数微小扰动
            rotation_.Vector2Matrix(result.tail<3>(),dR);
            Vec3  dt = result.head<3>();
            td = dR * td + dt;
            Rd = dR * Rd;
            se3 = result;
            if(result.norm() < 1e-6) break;
        }
        R = Rd;
        t = td;
        return true;
    }
    bool Imporve_T::LDLT(Mat66 H,Eigen::Matrix<double,6,1> b,Eigen::Matrix<double,6,1>& result){
        double D[6];
        Mat66 L = Mat66::Identity();
        for(int j = 0;j<6;++j){
            double d = H(j,j);
            for(int k = 0;k<j;++k){
                d -=  L(j,k)*L(j,k)*D[k];
            }
            D[j] = d;
            
            if (std::abs(D[j]) < 1e-12) return false;

            for(int i = j+1;i<6;++i){
                double s = H(i,j);
                for(int k = 0;k<j;++k){
                    s -= L(i,k)*L(j,k)*D[k];
                }
                L(i,j) = s/D[j];
            }
        }

        //求yi
        double y[6];
        for(int i = 0;i<6;++i){
            double s = b(i);
            for(int k=0;k<i;++k){
                s -= L(i,k)*y[k];
            }
            y[i] = s;
        }

        //求zi
        double z[6];
        for(int i = 0;i<6;++i) z[i]=y[i]/D[i];

        //求xi
        for(int i = 5;i >= 0;--i){
            double s = z[i];
            for(int k = i+1;k<6;++k){
                s -= L(k,i) * result(k);
            }
            result(i) = s;
        }
        return true;
    }
    //雅可比迭代出来的是轴角
    
}