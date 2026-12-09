
#pragma once

#ifndef MYSLAM_REALSENSE_H
#define MYSLAM_REALSENSE_H

#include "myslam/camera.h"
#include "myslam/frame.h"
#include "myslam/common_include.h"

#include <librealsense2/rs.hpp>

namespace myslam {

class RealSense {
public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW;

    typedef std::shared_ptr<RealSense> Ptr;

    RealSense() = default;

    bool Init();

    Frame::Ptr NextFrame();

    Camera::Ptr GetCamera(int camera_id) const {
        return cameras_.at(camera_id);
    }

    void Stop();

private:
    rs2::pipeline pipe_;

    rs2::config cfg_;

    std::vector<Camera::Ptr> cameras_;

    bool started_ = false;
};

}  // namespace myslam

#endif
