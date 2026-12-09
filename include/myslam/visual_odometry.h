#pragma once
#ifndef MYSLAM_VISUAL_ODOMETRY_H
#define MYSLAM_VISUAL_ODOMETRY_H

#include "myslam/backend.h"
#include "myslam/common_include.h"
#include "myslam/dataset.h"
#include "myslam/frontend.h"
#include "myslam/viewer.h"
#include "myslam/realsense.h"

namespace myslam {

/**
 * VO 对外接口
 */
class VisualOdometry {
   public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW;
    typedef std::shared_ptr<VisualOdometry> Ptr;

    /// constructor with config file
    VisualOdometry(std::string &config_path);//	接收配置文件路径

    /**
     * do initialization things before run
     * @return true if success
     */
    bool Init();        //初始化各个模块，建立模块之间的关联

    /**
     * start vo in the dataset
     */
    void Run();         //控制整个视觉里程计的运行循环

    /**
     * Make a step forward in dataset
     */
    bool Step();        //读取下一帧图像，交给前端处理

    /// 获取前端状态
    FrontendStatus GetFrontendStatus() const { return frontend_->GetStatus(); }

    //保存地图
    void SaveMap(const std::string& filename);          //保存完整地图点云

    void SaveCameras(const std::string& filename);      //保存全部关键帧的相机视锥

   private:
    bool inited_ = false;
    std::string config_file_path_;

    Frontend::Ptr frontend_ = nullptr;
    Backend::Ptr backend_ = nullptr;
    Map::Ptr map_ = nullptr;
    Viewer::Ptr viewer_ = nullptr;

    // dataset
    Dataset::Ptr dataset_ = nullptr;

    //ralsense
    RealSense::Ptr realsense_ = nullptr;

    bool use_realsense_ = true;//决定使用哪种输入方式:数据集还是相机
};
}  // namespace myslam

#endif  // MYSLAM_VISUAL_ODOMETRY_H
