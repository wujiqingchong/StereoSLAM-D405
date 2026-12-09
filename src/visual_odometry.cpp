//
// Created by gaoxiang on 19-5-4.
//
#include "myslam/visual_odometry.h"
#include <chrono>
#include "myslam/config.h"
#include <fstream>
#include <vector>
#include <iomanip>
#include <algorithm>
#include <csignal>

namespace {

volatile std::sig_atomic_t running = 1;

void SignalHandler(int) {
    running = 0;
}

}

namespace myslam {

VisualOdometry::VisualOdometry(std::string &config_path)
    : config_file_path_(config_path) {}


bool VisualOdometry::Init() {
    // 1. 读取配置文件
    if (!Config::SetParameterFile(config_file_path_)) {
        return false;
    }

    Camera::Ptr camera_left;
    Camera::Ptr camera_right;

    // 2. 选择数据来源
    if (use_realsense_) {

        realsense_ = RealSense::Ptr(new RealSense);

        if (!realsense_->Init())
            return false;

        camera_left = realsense_->GetCamera(0);
        camera_right = realsense_->GetCamera(1);

    } else {

        dataset_ = Dataset::Ptr(
            new Dataset(
                Config::Get<std::string>("dataset_dir")
            )
        );

        if (!dataset_->Init())
            return false;

        camera_left = dataset_->GetCamera(0);
        camera_right = dataset_->GetCamera(1);
    }

    // 3. 创建各个模块
    frontend_ = Frontend::Ptr(new Frontend);
    backend_ = Backend::Ptr(new Backend);
    map_ = Map::Ptr(new Map);
    viewer_ = Viewer::Ptr(new Viewer);

    // 4. 建立模块之间的联系
    frontend_->SetBackend(backend_);
    frontend_->SetMap(map_);
    frontend_->SetViewer(viewer_);
    frontend_->SetCameras(camera_left, camera_right);

    backend_->SetMap(map_);
    backend_->SetCameras(camera_left, camera_right);

    viewer_->SetMap(map_);

    return true;
}


void VisualOdometry::Run() {

    running = 1;
    std::signal(SIGINT, SignalHandler);

    while (running) {

        LOG(INFO) << "VO is running";

        if (!Step()) {
            break;
        }
    }

    // 停止相机
    if (realsense_) {
        realsense_->Stop();
    }

    // 停止后端
    backend_->Stop();

    // 保存实验结果
    SaveMap("./results/map.ply");
    SaveCameras("./results/cameras.obj");

    // 关闭可视化线程
    viewer_->Close();

    LOG(INFO) << "VO exit";
}

bool VisualOdometry::Step() {
    Frame::Ptr new_frame;

    if (use_realsense_) {
        new_frame = realsense_->NextFrame();
    } else {
        new_frame = dataset_->NextFrame();
    }
    if (new_frame == nullptr) return false;

    auto t1 = std::chrono::steady_clock::now();
    bool success = frontend_->AddFrame(new_frame);
    if (frontend_->GetStatus() == FrontendStatus::LOST) {
    LOG(WARNING) << "SLAM tracking lost!";
    return false;
}
    auto t2 = std::chrono::steady_clock::now();
    auto time_used =
        std::chrono::duration_cast<std::chrono::duration<double>>(t2 - t1);
    LOG(INFO) << "VO cost time: " << time_used.count() << " seconds.";
    return success;
}


void VisualOdometry::SaveMap(const std::string& filename) {
    // 1. 获取全部地图点
    auto landmarks = map_->GetAllMapPoints();

    std::vector<Vec3> points;

    // 2. 提取有效地图点的三维坐标
    for (const auto& [id, mp] : landmarks) {
        if (!mp || mp->is_outlier_)
            continue;

        Vec3 pos = mp->Pos();

        if (!pos.allFinite())
            continue;

        points.push_back(pos);
    }

    // 3. 创建输出文件
    std::ofstream fout(filename);

    if (!fout.is_open()) {
        LOG(ERROR) << "Cannot create map file: " << filename;
        return;
    }

    // 4. 写入 PLY 文件头
    fout << "ply\n";
    fout << "format ascii 1.0\n";
    fout << "element vertex " << points.size() << "\n";
    fout << "property double x\n";
    fout << "property double y\n";
    fout << "property double z\n";
    fout << "end_header\n";

    // 5. 写入所有地图点坐标
    fout << std::setprecision(17);

    for (const auto& pos : points) {
        fout << pos.x() << " "
             << pos.y() << " "
             << pos.z() << "\n";
    }

    // 6. 关闭文件
    fout.close();

    LOG(INFO) << "Saved " << points.size()
              << " map points to " << filename;
}


void VisualOdometry::SaveCameras(const std::string& filename) {
    // 1. 获取所有关键帧
    auto keyframes = map_->GetAllKeyFrames();

    // 2. 将关键帧按照ID排序
    std::vector<Frame::Ptr> frames;

    for (const auto& [id, frame] : keyframes) {
        if (frame)
            frames.push_back(frame);
    }

    std::sort(frames.begin(), frames.end(),
        [](const Frame::Ptr& a, const Frame::Ptr& b) {
            return a->keyframe_id_ < b->keyframe_id_;
        });

    // 3. 创建OBJ文件
    std::ofstream fout(filename);

    if (!fout.is_open()) {
        LOG(ERROR) << "Cannot create file: " << filename;
        return;
    }

    fout << std::setprecision(17);

    // 4. 在相机坐标系下定义相机视锥
    double scale = 0.4;

    std::vector<Vec3> camera_points = {
        Vec3(0, 0, 0),
        Vec3(-scale * 0.5, -scale * 0.375, scale),
        Vec3( scale * 0.5, -scale * 0.375, scale),
        Vec3( scale * 0.5,  scale * 0.375, scale),
        Vec3(-scale * 0.5,  scale * 0.375, scale)
    };

    // OBJ的顶点编号从1开始
    size_t index = 1;

    // 5. 遍历所有关键帧
    for (const auto& frame : frames) {

        // 获取相机到世界坐标系的变换
        SE3 Twc = frame->Pose().inverse();

        // 每个关键帧定义为一个OBJ对象
        fout << "o camera_" << frame->keyframe_id_ << "\n";

        // 6. 将相机视锥顶点转换到世界坐标系
        for (const auto& p : camera_points) {
            Vec3 pw = Twc * p;

            fout << "v "
                 << pw.x() << " "
                 << pw.y() << " "
                 << pw.z() << "\n";
        }

        // 7. 连接相机中心与四个角点
        fout << "l " << index << " " << index + 1 << "\n";
        fout << "l " << index << " " << index + 2 << "\n";
        fout << "l " << index << " " << index + 3 << "\n";
        fout << "l " << index << " " << index + 4 << "\n";

        // 8. 连接视锥的矩形边框
        fout << "l " << index + 1 << " " << index + 2 << "\n";
        fout << "l " << index + 2 << " " << index + 3 << "\n";
        fout << "l " << index + 3 << " " << index + 4 << "\n";
        fout << "l " << index + 4 << " " << index + 1 << "\n";

        // 下一张相机有5个新的顶点
        index += 5;
    }

    fout.close();

    LOG(INFO) << "Saved " << frames.size()
              << " keyframe cameras to " << filename;
}


}  // namespace myslam
