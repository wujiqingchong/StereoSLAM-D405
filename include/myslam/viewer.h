//
// Created by gaoxiang on 19-5-4.
//

#ifndef MYSLAM_VIEWER_H
#define MYSLAM_VIEWER_H

#include <thread>
#include <pangolin/pangolin.h>

#include "myslam/common_include.h"
#include "myslam/frame.h"
#include "myslam/map.h"
#include <atomic>
#include <vector>

namespace myslam {

/**
 * 可视化
 */
class Viewer {
   public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW;
    typedef std::shared_ptr<Viewer> Ptr;

    Viewer();       //创建可视化线程

    void SetMap(Map::Ptr map) {
    std::unique_lock<std::mutex> lock(viewer_data_mutex_);
    map_ = map;
    }

    void Close();       //关闭可视化线程

    // 增加一个当前帧
    void AddCurrentFrame(Frame::Ptr current_frame);     //接收当前帧

    // 更新地图
    void UpdateMap();       //获取最新地图数据

   private:
    void ThreadLoop();      //可视化主循环

    void DrawMapPoints();       //绘制地图点和所有关键帧

    void DrawFrame(
    const SE3& pose,
    const float* color);

    void FollowCurrentFrame(
    pangolin::OpenGlRenderState& vis_camera);

    cv::Mat PlotFrameImage(Frame::Ptr frame);

    Map::Ptr map_ = nullptr;

    std::thread viewer_thread_;     //可视化线程
    std::atomic<bool> viewer_running_{true};    //控制线程是否继续运行

    // 当前帧的显示数据
    SE3 current_pose_;
    cv::Mat current_image_;
    bool has_current_frame_ = false;

    // 全局关键帧位姿快照
    std::vector<SE3> keyframe_poses_;

    // 全局地图点坐标快照
    std::vector<Vec3> landmark_positions_;

    bool map_updated_ = false;      //地图更新标志

    std::mutex viewer_data_mutex_;
};
}  // namespace myslam

#endif  // MYSLAM_VIEWER_H
