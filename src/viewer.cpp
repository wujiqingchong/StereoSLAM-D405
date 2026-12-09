//
// Created by gaoxiang on 19-5-4.
//
#include "myslam/viewer.h"
#include "myslam/feature.h"
#include "myslam/frame.h"

#include <pangolin/pangolin.h>
#include <opencv2/opencv.hpp>
#include <thread>
#include <chrono>

namespace myslam {

Viewer::Viewer() {
    viewer_thread_ = std::thread(std::bind(&Viewer::ThreadLoop, this));
}

void Viewer::Close() {

    viewer_running_.store(false);

    if (viewer_thread_.joinable()) {

        viewer_thread_.join();
    }
}

void Viewer::AddCurrentFrame(Frame::Ptr current_frame) {

    if (!current_frame)
        return;

    // 生成当前帧的数据快照
    SE3 pose = current_frame->Pose();

    cv::Mat image = PlotFrameImage(current_frame);

    // 只在更新显示数据时加锁
    std::unique_lock<std::mutex> lock(viewer_data_mutex_);

    current_pose_ = pose;

    current_image_ = image;

    has_current_frame_ = true;
}

void Viewer::UpdateMap() {

    Map::Ptr map;

    {
        std::unique_lock<std::mutex> lock(viewer_data_mutex_);
        map = map_;
    }

    if (!map)
        return;

    auto keyframes = map->GetAllKeyFrames();
    auto landmarks = map->GetAllMapPoints();

    // 临时保存地图快照
    std::vector<SE3> poses;
    std::vector<Vec3> positions;

    poses.reserve(keyframes.size());
    positions.reserve(landmarks.size());

    // 复制所有关键帧位姿
    for (const auto& item : keyframes) {

        if (item.second) {
            poses.push_back(item.second->Pose());
        }
    }

    // 复制所有地图点坐标
    for (const auto& item : landmarks) {

        if (item.second) {
            positions.push_back(item.second->Pos());
        }
    }

    // 更新 Viewer 的显示数据
    std::unique_lock<std::mutex> lock(viewer_data_mutex_);

    keyframe_poses_.swap(poses);

    landmark_positions_.swap(positions);

    map_updated_ = true;
}

void Viewer::ThreadLoop() {
    pangolin::CreateWindowAndBind("MySLAM", 1024, 768);
    glEnable(GL_DEPTH_TEST);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);

    pangolin::OpenGlRenderState vis_camera(
        pangolin::ProjectionMatrix(1024, 768, 400, 400, 512, 384, 0.1, 1000),
        pangolin::ModelViewLookAt(0, -5, -10, 0, 0, 0, 0.0, -1.0, 0.0));

    // Add named OpenGL viewport to window and provide 3D Handler
    pangolin::View& vis_display =
        pangolin::CreateDisplay()
            .SetBounds(0.0, 1.0, 0.0, 1.0, -1024.0f / 768.0f)
            .SetHandler(new pangolin::Handler3D(vis_camera));

    const float blue[3] = {0, 0, 1};
    const float green[3] = {0, 1, 0};

    while (!pangolin::ShouldQuit() &&
       viewer_running_.load()) {

    glClear(GL_COLOR_BUFFER_BIT |
            GL_DEPTH_BUFFER_BIT);

    glClearColor(1.0f, 1.0f, 1.0f, 1.0f);

    vis_display.Activate(vis_camera);

    cv::Mat display_image;

    {
        std::unique_lock<std::mutex> lock(
            viewer_data_mutex_
        );

        if (has_current_frame_) {

            DrawFrame(current_pose_, green);

            FollowCurrentFrame(vis_camera);

            display_image = current_image_;
        }

        DrawMapPoints();
    }

    // 以下操作不再占用互斥锁
    if (!display_image.empty()) {

        cv::imshow("image", display_image);

        cv::waitKey(1);
    }

    pangolin::FinishFrame();

    std::this_thread::sleep_for(
        std::chrono::milliseconds(5)
    );
    }

    LOG(INFO) << "Stop viewer";
}

cv::Mat Viewer::PlotFrameImage(Frame::Ptr frame) {

    cv::Mat img_out;

    cv::cvtColor(
        frame->left_img_,
        img_out,
        cv::COLOR_GRAY2BGR
    );

    for (size_t i = 0;
         i < frame->features_left_.size();
         ++i) {

        auto feat = frame->features_left_[i];

        if (feat->map_point_.lock()) {

            cv::circle(
                img_out,
                feat->position_.pt,
                2,
                cv::Scalar(0, 250, 0),
                2
            );
        }
    }

    return img_out;
}

void Viewer::FollowCurrentFrame(
    pangolin::OpenGlRenderState& vis_camera) {

    SE3 Twc = current_pose_.inverse();

    pangolin::OpenGlMatrix m(Twc.matrix());

    vis_camera.Follow(m, true);
}

void Viewer::DrawFrame(
    const SE3& pose,
    const float* color) {

    SE3 Twc = pose.inverse();
    const float sz = 0.3;
    const int line_width = 1.0;
    const float fx = 400;
    const float fy = 400;
    const float cx = 512;
    const float cy = 384;
    const float width = 1080;
    const float height = 768;

    glPushMatrix();

    Sophus::Matrix4f m = Twc.matrix().template cast<float>();
    glMultMatrixf((GLfloat*)m.data());

    if (color == nullptr) {
        glColor3f(1, 0, 0);
    } else
        glColor3f(color[0], color[1], color[2]);

    glLineWidth(line_width);
    glBegin(GL_LINES);
    glVertex3f(0, 0, 0);
    glVertex3f(sz * (0 - cx) / fx, sz * (0 - cy) / fy, sz);
    glVertex3f(0, 0, 0);
    glVertex3f(sz * (0 - cx) / fx, sz * (height - 1 - cy) / fy, sz);
    glVertex3f(0, 0, 0);
    glVertex3f(sz * (width - 1 - cx) / fx, sz * (height - 1 - cy) / fy, sz);
    glVertex3f(0, 0, 0);
    glVertex3f(sz * (width - 1 - cx) / fx, sz * (0 - cy) / fy, sz);

    glVertex3f(sz * (width - 1 - cx) / fx, sz * (0 - cy) / fy, sz);
    glVertex3f(sz * (width - 1 - cx) / fx, sz * (height - 1 - cy) / fy, sz);

    glVertex3f(sz * (width - 1 - cx) / fx, sz * (height - 1 - cy) / fy, sz);
    glVertex3f(sz * (0 - cx) / fx, sz * (height - 1 - cy) / fy, sz);

    glVertex3f(sz * (0 - cx) / fx, sz * (height - 1 - cy) / fy, sz);
    glVertex3f(sz * (0 - cx) / fx, sz * (0 - cy) / fy, sz);

    glVertex3f(sz * (0 - cx) / fx, sz * (0 - cy) / fy, sz);
    glVertex3f(sz * (width - 1 - cx) / fx, sz * (0 - cy) / fy, sz);

    glEnd();
    glPopMatrix();
}

void Viewer::DrawMapPoints() {

    const float red[3] = {1.0, 0, 0};

    // 绘制所有关键帧
    for (const auto& pose : keyframe_poses_) {

        DrawFrame(pose, red);
    }

    // 绘制所有地图点
    glPointSize(2);

    glBegin(GL_POINTS);

    for (const auto& pos : landmark_positions_) {

        glColor3f(red[0], red[1], red[2]);

        glVertex3d(pos[0], pos[1], pos[2]);
    }

    glEnd();
}

}  // namespace myslam
