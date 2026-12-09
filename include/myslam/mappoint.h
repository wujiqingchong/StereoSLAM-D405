#pragma once
#ifndef MYSLAM_MAPPOINT_H
#define MYSLAM_MAPPOINT_H
    
#include "myslam/common_include.h"
#include <limits>

namespace myslam {

struct Frame;

struct Feature;
 
/**
 * 路标点类
 * 特征点在三角化之后形成路标点
 */
struct MapPoint {
   public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW;
    typedef std::shared_ptr<MapPoint> Ptr;
    unsigned long id_ = 0;       // ID
    bool is_outlier_ = false;   //是否为异常地图点
    Vec3 pos_ = Vec3::Zero();   // Position in world  地图点在世界坐标系下的三维坐标
    std::mutex data_mutex_;     //保护共享数据的互斥锁
    int observed_times_ = 0;    // being observed by feature matching algo.当前登记的观测数量
    std::list<std::weak_ptr<Feature>> observations_;    //观测到该地图点的 Feature 集合
    // 创建该地图点的参考关键帧ID
    unsigned long reference_kf_id_ = std::numeric_limits<unsigned long>::max();

    MapPoint() {}

    MapPoint(long id, Vec3 position);

    Vec3 Pos() {                                                 //三维地图点坐标
        std::unique_lock<std::mutex> lck(data_mutex_);
        return pos_;
    }

    void SetPos(const Vec3 &pos) {
        std::unique_lock<std::mutex> lck(data_mutex_);
        pos_ = pos;
    };

    void AddObservation(std::shared_ptr<Feature> feature) {
        std::unique_lock<std::mutex> lck(data_mutex_);              //将一个新的 Feature 添加到观测链表中。
        observations_.push_back(feature);
        observed_times_++;
    }

    void RemoveObservation(std::shared_ptr<Feature> feat);      //删除某个 Feature 与地图点之间的观测关系

    std::list<std::weak_ptr<Feature>> GetObs() {
        std::unique_lock<std::mutex> lck(data_mutex_);
        return observations_;
    }

    // factory function
    static MapPoint::Ptr CreateNewMappoint();
};
}  // namespace myslam

#endif  // MYSLAM_MAPPOINT_H
