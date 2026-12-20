#include "viewer.hpp"

namespace YM_SLAM{
    static void DrawCamera(const Vec3& C,const Mat33& R_cw,float f){
        const float w = 0.6f * f,h = 0.45*f;//f:fx

        //光心和相机框
        const Vec3 pc[5] = {
            Vec3(0,0,0),
            Vec3(-w,-h,f),
            Vec3(w,-h,f),
            Vec3(w,h,f),
            Vec3(-w,h,f),
        };
        //世界点
        Vec3 pw[5];
        for(int i = 0;i<5;i++){
            pw[i] = R_cw.transpose() * pc[i] + C;
        }

        glBegin(GL_LINES);
        for(int i = 1;i<=4;++i){
            glVertex3f(pw[0](0),pw[0](1),pw[0](2));
            glVertex3f(pw[i](0),pw[i](1),pw[i](2));
        }
        for(int i = 1;i<=4;++i){
            const Vec3& a = pw[i];
            const Vec3& b = pw[(i % 4) + 1];
            glVertex3f(a(0),a(1),a(2));
            glVertex3f(b(0),b(1),b(2));
        }
        glEnd();
    }

    struct Viewer::Impl{
        pangolin::View* d3d = nullptr;
        pangolin::View* dimg = nullptr;
        pangolin::OpenGlRenderState* cam = nullptr;
        pangolin::GlTexture*       tex  = nullptr;
        std::vector<Vec3> traj;
        bool inited = false;
    };

    Viewer::Viewer() : impl_(new Impl) {}

    Viewer::~Viewer()
    {
        delete impl_->tex;
        delete impl_->cam;
    }
    void Viewer::Init(int win_w, int win_h, const std::string& title)
    {
        if (impl_->inited) return;

        pangolin::CreateWindowAndBind(title, win_w, win_h);
        glEnable(GL_DEPTH_TEST);

        const int w3d = win_w * 6 / 10;

        impl_->cam = new pangolin::OpenGlRenderState(
            pangolin::ProjectionMatrix(w3d, win_h, 500, 500,
                                    w3d / 2, win_h / 2, 0.05, 5000),
            pangolin::ModelViewLookAt(0, -2.5, 3.0, 0, 0, 0, pangolin::AxisY));

        impl_->d3d = &pangolin::CreateDisplay()
            .SetBounds(0.0, 1.0, 0.0, 0.6, -float(w3d) / float(win_h))
            .SetHandler(new pangolin::Handler3D(*impl_->cam));

        impl_->dimg = &pangolin::CreateDisplay()
            .SetBounds(0.0, 0.56, 0.6, 1.0, 1280.0f / 1024.0f);

        impl_->inited = true;
    }
    void Viewer::Render(const Frame& f,bool pose_ok){
        if(!impl_ -> inited) return;

        const Vec3 C = -f.R.transpose() * f.t_cw; //相机中心，世界系
        if (pose_ok) impl_->traj.push_back(C);

        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

        // ---------------- 3D 视图 ----------------
        impl_->d3d->Activate(*impl_->cam);
        pangolin::glDrawAxis(0.3f);

        // 当前帧点云
        glPointSize(2.5f);
        glBegin(GL_POINTS);
        glColor3f(0.20f, 0.90f, 0.35f);
        for (const auto& ft : f.feats) {
            if (!ft.mp || ft.mp->bad) continue;
            glColor3f(0.20f, 0.90f, 0.35f);
            glVertex3f(ft.mp->Pw(0), ft.mp->Pw(1), ft.mp->Pw(2));
        }
        glEnd();

        // 轨迹
        if (impl_->traj.size() > 1) {
            glLineWidth(2.0f);
            glColor3f(1.0f, 0.55f, 0.1f);
            glBegin(GL_LINE_STRIP);
            for (const auto& c : impl_->traj) glVertex3f(c(0), c(1), c(2));
            glEnd();
            glLineWidth(1.0f);
        }

        // 当前相机视锥
        glColor3f(0.20f, 0.65f, 1.0f);
        DrawCamera(C, f.R, 0.08f);

        // ---------------- 图像视图 ----------------
        if (!f.img_l.empty()) {
            cv::Mat img8, vis;
            f.img_l.convertTo(img8, CV_8U, 255.0);      // CV_32F[0,1] -> CV_8U
            if (img8.channels() == 1) cv::cvtColor(img8, vis, cv::COLOR_GRAY2BGR);
            else                      vis = img8;

            for (const auto& ft : f.feats) {
                cv::Scalar c(0, 0, 255);
                if (ft.mp && !ft.mp->bad) {
                    c = (ft.mp->success >= 3) ? cv::Scalar(0, 255, 0)
                                        : cv::Scalar(0, 255, 255);
                }
                cv::circle(vis, ft.uv, 3, c, -1);
            }

            if (!impl_->tex ||
                impl_->tex->width  != vis.cols ||
                impl_->tex->height != vis.rows) {
                delete impl_->tex;
                impl_->tex = new pangolin::GlTexture(vis.cols, vis.rows, GL_RGB8);
            }
            impl_->tex->Upload(vis.data, GL_BGR, GL_UNSIGNED_BYTE);

            impl_->dimg->Activate();
            impl_->tex->RenderToViewportFlipY();
        }

        pangolin::FinishFrame();
    }
    bool Viewer::ShouldQuit() const
    {
        return pangolin::ShouldQuit();
    }

    void Viewer::Clear()
    {
        impl_->traj.clear();
    }

    const std::vector<Vec3>& Viewer::Trajectory() const
    {
        return impl_->traj;
    }



}
