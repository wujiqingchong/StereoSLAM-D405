
#include "myslam/realsense.h"

#include <opencv2/opencv.hpp>

namespace myslam {

bool RealSense::Init() {
    try {
        // 1. 配置左右目数据流
        cfg_.enable_stream(
            RS2_STREAM_INFRARED, 1,
            640, 480, RS2_FORMAT_Y8, 30);

        cfg_.enable_stream(
            RS2_STREAM_INFRARED, 2,
            640, 480, RS2_FORMAT_Y8, 30);

        // 2. 启动相机
        auto profile = pipe_.start(cfg_);
        started_ = true;

        // 3. 获取左右目数据流配置
        auto left_profile =
            profile.get_stream(RS2_STREAM_INFRARED, 1)
                   .as<rs2::video_stream_profile>();

        auto right_profile =
            profile.get_stream(RS2_STREAM_INFRARED, 2)
                   .as<rs2::video_stream_profile>();

        // 4. 获取左右目内参
        auto left_intr = left_profile.get_intrinsics();
        auto right_intr = right_profile.get_intrinsics();

        // 5. 获取左目到右目的外参
        auto extr =
            left_profile.get_extrinsics_to(right_profile);

        Mat33 R;

        for (int row = 0; row < 3; row++) {
            for (int col = 0; col < 3; col++) {
                R(row, col) = extr.rotation[col * 3 + row];
            }
        }

        Vec3 t(
            extr.translation[0],
            extr.translation[1],
            extr.translation[2]
        );

        double baseline = t.norm();

        // 6. 创建左目相机模型
        Camera::Ptr camera_left(new Camera(
            left_intr.fx,
            left_intr.fy,
            left_intr.ppx,
            left_intr.ppy,
            0.0,
            SE3()
        ));

        // 7. 创建右目相机模型
        Camera::Ptr camera_right(new Camera(
            right_intr.fx,
            right_intr.fy,
            right_intr.ppx,
            right_intr.ppy,
            baseline,
            SE3(SO3(R), t)
        ));

        cameras_.clear();
        cameras_.push_back(camera_left);
        cameras_.push_back(camera_right);

        LOG(INFO) << "RealSense initialized";
        LOG(INFO) << "Left camera K:\n" << camera_left->K();
        LOG(INFO) << "Right camera K:\n" << camera_right->K();
        LOG(INFO) << "Right camera translation: " << t.transpose();
        LOG(INFO) << "Baseline: " << baseline << " m";

        // 8. 等待自动曝光稳定
        for (int i = 0; i < 30; i++) {
            pipe_.wait_for_frames();
        }

        return true;

    } catch (const std::exception& e) {
        LOG(ERROR) << "RealSense initialization failed: "
                   << e.what();

        Stop();
        return false;
    }
}

Frame::Ptr RealSense::NextFrame() {
    if (!started_)
        return nullptr;

    try {
        while (true) {
            // 1. 获取一组双目图像
            rs2::frameset frames = pipe_.wait_for_frames();

            auto left = frames.get_infrared_frame(1);
            auto right = frames.get_infrared_frame(2);

            if (!left || !right)
                continue;

            // 2. 转换为 OpenCV Mat
            cv::Mat left_img(
                left.get_height(),
                left.get_width(),
                CV_8UC1,
                (void*)left.get_data(),
                left.get_stride_in_bytes()
            );

            cv::Mat right_img(
                right.get_height(),
                right.get_width(),
                CV_8UC1,
                (void*)right.get_data(),
                right.get_stride_in_bytes()
            );

            // 3. 创建 Frame 对象
            Frame::Ptr new_frame = Frame::CreateFrame();

            new_frame->left_img_ = left_img.clone();
            new_frame->right_img_ = right_img.clone();

            // 毫秒转换为秒
            new_frame->time_stamp_ =
                left.get_timestamp() / 1000.0;

            // 4. 返回当前帧
            return new_frame;
        }

    } catch (const std::exception& e) {
        LOG(ERROR) << "RealSense capture failed: "
                   << e.what();

        return nullptr;
    }
}

void RealSense::Stop() {
    if (started_) {
        pipe_.stop();
        started_ = false;
        LOG(INFO) << "RealSense stopped";
    }
}

}  // namespace myslam
