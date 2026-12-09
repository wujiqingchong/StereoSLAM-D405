//
// Created by gaoxiang on 19-5-2.
//

#ifndef MYSLAM_BACKEND_H
#define MYSLAM_BACKEND_H

#include "myslam/common_include.h"
#include "myslam/frame.h"
#include "myslam/map.h"

namespace myslam {
class Map;

/**
 * 后端
 * 有单独优化线程，在Map更新时启动优化
 * Map更新由前端触发
 */ 
class Backend {
   public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW;
    typedef std::shared_ptr<Backend> Ptr;

    /// 构造函数中启动优化线程并挂起
    Backend();

    // 设置左右目的相机，用于获得内外参
    void SetCameras(Camera::Ptr left, Camera::Ptr right) {
        cam_left_ = left;
        cam_right_ = right;
    }

    /// 设置地图
    void SetMap(std::shared_ptr<Map> map) { map_ = map; }

    /// 触发地图更新，启动优化
    void UpdateMap();

    /// 关闭后端线程
    void Stop();

    // 获取地图操作锁
    std::unique_lock<std::mutex> LockMap() {
        return std::unique_lock<std::mutex>(
            map_access_mutex_
        );
}

   private:
    /// 后端线程
    void BackendLoop();

    /// 对给定关键帧和路标点进行优化
    void Optimize(Map::KeyframesType& keyframes, Map::LandmarksType& landmarks);

    std::shared_ptr<Map> map_;  //	指向前后端共享的地图对象
    std::thread backend_thread_;    //后端优化线程
    std::mutex data_mutex_;     //后端使用的互斥锁

    std::condition_variable map_update_;        //条件变量，用于等待和唤醒后端
    std::atomic<bool> backend_running_;         //控制后端线程是否继续运行

    Camera::Ptr cam_left_ = nullptr, cam_right_ = nullptr;      //左相机模型  右相机模型

    // 保护前端、后端之间的地图操作
    std::mutex map_access_mutex_;

    // 是否存在待处理的地图更新任务
    bool map_update_pending_ = false;
};

}  // namespace myslam

#endif  // MYSLAM_BACKEND_H