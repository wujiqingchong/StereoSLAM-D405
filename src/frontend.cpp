//
// Created by gaoxiang on 19-5-2.
//

#include <opencv2/opencv.hpp>

#include "myslam/algorithm.h"
#include "myslam/backend.h"
#include "myslam/config.h"
#include "myslam/feature.h"
#include "myslam/frontend.h"
#include "myslam/g2o_types.h"
#include "myslam/map.h"
#include "myslam/viewer.h"
#include <chrono>
#include <opencv2/calib3d.hpp>
#include <unordered_set>
#include <algorithm>
#include <map>
#include <g2o/core/block_solver.h>
#include <g2o/core/optimization_algorithm_levenberg.h>
#include <g2o/core/sparse_optimizer.h>
#include <g2o/solvers/dense/linear_solver_dense.h>
#include <g2o/solvers/eigen/linear_solver_eigen.h>
#include <fstream>
#include <iomanip>
#include <cmath>

namespace myslam {

Frontend::Frontend() {
    gftt_ =
        cv::GFTTDetector::create(Config::Get<int>("num_features"), 0.01, 20);
    num_features_init_ = Config::Get<int>("num_features_init");
    num_features_ = Config::Get<int>("num_features");

    orb_ = cv::ORB::create(500);
}

bool Frontend::AddFrame(myslam::Frame::Ptr frame) {
    // 获取地图操作锁
    auto map_lock = backend_->LockMap();
    current_frame_ = frame;

    switch (status_) {
        case FrontendStatus::INITING:            //系统尚未完成初始化
            StereoInit();
            break;
        case FrontendStatus::TRACKING_GOOD:     //跟踪质量良好
        case FrontendStatus::TRACKING_BAD:      //跟踪质量较差
            Track();
            break;
        case FrontendStatus::LOST:              //跟踪丢失
            Reset();
            break;
    }

    last_frame_ = current_frame_;
    return true;
}

bool Frontend::Track() {
    loop_corrected_this_frame_ = false;
    if (last_frame_) {
        current_frame_->SetPose(relative_motion_ * last_frame_->Pose());  // T_{k,w}=T_{k-1,k-2}T_{k-1,w}
    }   //1.预测当前帧位姿 (恒速运动模型)

    
    auto t1 = std::chrono::steady_clock::now();
    auto t2 = std::chrono::steady_clock::now();

    t1 = std::chrono::steady_clock::now();
    int num_track_last = TrackLastFrame();  //2.跟踪上一帧特征点  TrackLastFrame()：LK 光流
    t2 = std::chrono::steady_clock::now();
    std::chrono::duration<double> time_used = std::chrono::duration_cast<std::chrono::duration<double>>(t2 - t1);   
    LOG(INFO) << "TrackLastFrame() cost time:" << time_used.count() << " seconds.";


    t1 = std::chrono::steady_clock::now();  
    tracking_inliers_ = EstimateCurrentPose();  //3.精确估计当前帧位姿  g2o
    t2 = std::chrono::steady_clock::now();
    time_used = std::chrono::duration_cast<std::chrono::duration<double>>(t2 - t1);   
    LOG(INFO) << "EstimateCurrentPose() cost time:" << time_used.count() << " seconds.";

    if (tracking_inliers_ > num_features_tracking_) {   //4.判断跟踪质量  (依据有效内点数量更新状态)
        // tracking good
        status_ = FrontendStatus::TRACKING_GOOD;
    } else if (tracking_inliers_ > num_features_tracking_bad_) {
        // tracking bad
        status_ = FrontendStatus::TRACKING_BAD;
    } else {
        // lost
        status_ = FrontendStatus::LOST;
        LOG(WARNING) << "Tracking lost, skip mapping.";
        return false;
    }

    t1 = std::chrono::steady_clock::now();
    InsertKeyframe();       //5.判断是否插入关键帧
    t2 = std::chrono::steady_clock::now();
    time_used = std::chrono::duration_cast<std::chrono::duration<double>>(t2 - t1);
    LOG(INFO) << "InsertKeyframe() cost time:" << time_used.count() << " seconds.";

    t1 = std::chrono::steady_clock::now();    
    if (loop_corrected_this_frame_) {

        // 回环校正后重置恒速运动模型
        relative_motion_ = SE3();

        LOG(INFO) << "[Loop] Motion model reset.";

    } else {

        relative_motion_ =
            current_frame_->Pose() *
            last_frame_->Pose().inverse();
    }
    t2 = std::chrono::steady_clock::now();
    time_used =t2 - t1;
    LOG(INFO) << "relative_motion_ cost time:" << time_used.count() << " seconds.";


    t1 = std::chrono::steady_clock::now();   
    if (viewer_) viewer_->AddCurrentFrame(current_frame_);
    t2 = std::chrono::steady_clock::now();
    time_used = t2 - t1;
    LOG(INFO) << "AddCurrentFrame() cost time:" << time_used.count() << " seconds.";   

    return true;
}

// 判断当前帧是否需要成为关键帧。
// 如果成为关键帧，就补充新的特征点、生成新的三维地图点，并通知后端进行局部 BA 优化。
bool Frontend::InsertKeyframe() {
    if (tracking_inliers_ >= num_features_needed_for_keyframe_) {
        // still have enough features, don't insert keyframe
        return false;
    }
    // current frame is a new keyframe
    current_frame_->SetKeyFrame();
    map_->InsertKeyFrame(current_frame_);//设为关键帧和活跃帧

    LOG(INFO) << "Set frame " << current_frame_->id_ << " as keyframe "
              << current_frame_->keyframe_id_;

    SetObservationsForKeyFrame();//告诉已有的地图点：现在又多了一个关键帧中的 Feature 观测到了你。
    DetectFeatures();  // detect new features 补充新的特征点
    //光流法只是跟踪已有特征点，并不会主动发现新出现的特征点。
    //新检测的 Feature 此时还只有二维像素坐标，并没有三维世界坐标，所以接下来需要进行三角测量。

    // track in right image
    FindFeaturesInRight();
    //区别于TrackLastFrame()针对的是上一帧左图和当前帧左图，这个函数做的是当前帧左右图的匹配，为了做双目三角测量
    //新加入的帧的相机位姿已经g2o优化过了

    TriangulateNewPoints();

    // 保存相邻关键帧之间的位姿约束
    AddOdometryConstraint();

    // 回环检测
    ComputeLoopDescriptors();
    DetectLoop();

    // update backend because we have a new keyframe
    backend_->UpdateMap();

    if (viewer_) viewer_->UpdateMap();

    return true;
}

void Frontend::SetObservationsForKeyFrame() {
    for (auto &feat : current_frame_->features_left_) {
        auto mp = feat->map_point_.lock();
        if (mp) mp->AddObservation(feat);
    }
}

int Frontend::TriangulateNewPoints() {
    std::vector<SE3> poses{camera_left_->pose(), camera_right_->pose()};
    SE3 current_pose_Twc = current_frame_->Pose().inverse();
    int cnt_triangulated_pts = 0;
    for (size_t i = 0; i < current_frame_->features_left_.size(); ++i) {
        if (current_frame_->features_left_[i]->map_point_.expired() &&
            current_frame_->features_right_[i] != nullptr) {
            // 左图的特征点未关联地图点且存在右图匹配点，尝试三角化
            std::vector<Vec3> points{
                camera_left_->pixel2camera(
                    Vec2(current_frame_->features_left_[i]->position_.pt.x,
                         current_frame_->features_left_[i]->position_.pt.y)),
                camera_right_->pixel2camera(
                    Vec2(current_frame_->features_right_[i]->position_.pt.x,
                         current_frame_->features_right_[i]->position_.pt.y))};
            Vec3 pworld = Vec3::Zero();

            if (triangulation(poses, points, pworld) && pworld[2] > 0) {
                auto new_map_point = MapPoint::CreateNewMappoint();
                // 记录创建地图点的关键帧
                new_map_point->reference_kf_id_ =
                    current_frame_->keyframe_id_;
                pworld = current_pose_Twc * pworld;
                new_map_point->SetPos(pworld);
                new_map_point->AddObservation(
                    current_frame_->features_left_[i]);
                new_map_point->AddObservation(
                    current_frame_->features_right_[i]);

                current_frame_->features_left_[i]->map_point_ = new_map_point;
                current_frame_->features_right_[i]->map_point_ = new_map_point;
                map_->InsertMapPoint(new_map_point);
                cnt_triangulated_pts++;
            }
        }
    }
    LOG(INFO) << "new landmarks: " << cnt_triangulated_pts;
    return cnt_triangulated_pts;
}

int Frontend::EstimateCurrentPose() {
    // setup g2o
    typedef g2o::BlockSolver_6_3 BlockSolverType;       //位姿块为6维，路标块为3维
    typedef g2o::LinearSolverDense<BlockSolverType::PoseMatrixType>
        LinearSolverType;
    auto solver = new g2o::OptimizationAlgorithmLevenberg(
        std::make_unique<BlockSolverType>(
            std::make_unique<LinearSolverType>()));
    g2o::SparseOptimizer optimizer;
    optimizer.setAlgorithm(solver);

    // vertex
    VertexPose *vertex_pose = new VertexPose();  // camera vertex_pose
    vertex_pose->setId(0);
    vertex_pose->setEstimate(current_frame_->Pose());
    optimizer.addVertex(vertex_pose);

    // K
    Mat33 K = camera_left_->K();

    // edges
    int index = 1;
    std::vector<EdgeProjectionPoseOnly *> edges;
    std::vector<Feature::Ptr> features;
    for (size_t i = 0; i < current_frame_->features_left_.size(); ++i) {    //遍历当前帧中的所有特征点
        auto mp = current_frame_->features_left_[i]->map_point_.lock();
        if (mp) {
            features.push_back(current_frame_->features_left_[i]);
            EdgeProjectionPoseOnly *edge =              //创建一条只优化相机位姿的重投影误差边。
                new EdgeProjectionPoseOnly(mp->pos_, K);
            edge->setId(index);
            edge->setVertex(0, vertex_pose);
            edge->setMeasurement(
                toVec2(current_frame_->features_left_[i]->position_.pt));//position_.pt 存储的是刚才通过 LK 光流法得到的当前帧二维像素坐标。
            edge->setInformation(Eigen::Matrix2d::Identity());
            edge->setRobustKernel(new g2o::RobustKernelHuber);
            edges.push_back(edge);
            optimizer.addEdge(edge);
            index++;
        }
    }
    //已知三维坐标+待优化位姿+相机内参-->预测像素坐标      和实际预测做残差


    // estimate the Pose the determine the outliers
    const double chi2_th = 5.991;
    int cnt_outlier = 0;
    for (int iteration = 0; iteration < 4; ++iteration) {
        vertex_pose->setEstimate(current_frame_->Pose());
        optimizer.initializeOptimization();
        optimizer.optimize(10);
        cnt_outlier = 0;

        // count the outliers
        for (size_t i = 0; i < edges.size(); ++i) {
            auto e = edges[i];
            if (features[i]->is_outlier_) {
                e->computeError();
            }
            if (e->chi2() > chi2_th) {
                features[i]->is_outlier_ = true;
                e->setLevel(1);
                cnt_outlier++;
            } else {
                features[i]->is_outlier_ = false;
                e->setLevel(0);
            };

            if (iteration == 2) {
                e->setRobustKernel(nullptr);
            }
        }
    }

    LOG(INFO) << "Outlier/Inlier in pose estimating: " << cnt_outlier << "/"
              << features.size() - cnt_outlier;
    // Set pose and outlier
    current_frame_->SetPose(vertex_pose->estimate());//将优化后的位姿写回当前帧

    LOG(INFO) << "Current Pose = \n" << current_frame_->Pose().matrix();

    for (auto &feat : features) {
        if (feat->is_outlier_) {
            feat->map_point_.reset();//Feature 不再关联原来的三维地图点,但是作者没删，觉得这个二维特征点以后有用
            feat->is_outlier_ = false;  // maybe we can still use it in future
        }
    }
    return features.size() - cnt_outlier;
}

//这个函数不负责计算相机位姿，也不负责生成三维地图点，它只负责建立当前帧的特征点及其与已有三维地图点的对应关系，为下一步位姿优化准备数据。
int Frontend::TrackLastFrame() {
    // use LK flow to estimate points in the right image
    std::vector<cv::Point2f> kps_last, kps_current; //上一帧特征点的实际像素坐标  当前帧特征点的初始预测坐标，光流计算后存储跟踪结果
    for (auto &kp : last_frame_->features_left_) {
        if (kp->map_point_.lock()) {    //kp是std::shared_ptr<Feature>
            // use project point
            auto mp = kp->map_point_.lock();
            auto px =
                camera_left_->world2pixel(mp->pos_, current_frame_->Pose());//将已知的三维地图点投影到当前帧图像上
            kps_last.push_back(kp->position_.pt);   //存入上一帧的实际像素坐标
            kps_current.push_back(cv::Point2f(px[0], px[1]));   //存入当前帧的预测像素坐标
        } else {    //如果该特征点没有关联三维地图点,只能假设相机的帧间运动较小，暂时认为这个特征点在当前帧中的位置与上一帧相同。
            kps_last.push_back(kp->position_.pt);
            kps_current.push_back(kp->position_.pt);
        }
    }
    //至此有了上一帧和当前帧的特征点，可以用光流法了
    //一般来说，是不需要先算当前帧特征点的，但是作者为了给光流法一个良好的初值，所以有kps_current。LK 光流法本身也是一个迭代求解问题，比较好的初始值有助于提高收敛成功率。

    std::vector<uchar> status;
    Mat error;
    cv::calcOpticalFlowPyrLK(
        last_frame_->left_img_, current_frame_->left_img_, kps_last,
        kps_current, status, error, cv::Size(11, 11), 3,
        cv::TermCriteria(cv::TermCriteria::COUNT + cv::TermCriteria::EPS, 30,
                         0.01),
        cv::OPTFLOW_USE_INITIAL_FLOW);

    int num_good_pts = 0;

    for (size_t i = 0; i < status.size(); ++i) {
        if (status[i]) {
            cv::KeyPoint kp(kps_current[i], 7); //kps_current[i] 是光流计算得到的二维像素坐标 7 表示特征点邻域的直径大小，单位是像素
            Feature::Ptr feature(new Feature(current_frame_, kp));               //这里已经建立了 Feature → Frame 的关联。
            feature->map_point_ = last_frame_->features_left_[i]->map_point_;   //建立 Feature → MapPoint 的关联。
            current_frame_->features_left_.push_back(feature);                  //建立 Frame → Feature 的关联。
            num_good_pts++;
        }
    }
    //还差最后一个MapPoint → Feature的关联。目前 Feature 知道自己对应哪个 MapPoint，但是 MapPoint 还不知道这个新 Feature 观测到了自己。
    //这一步放到了后面的 SetObservationsForKeyFrame() 函数中。

    //现在的关联足够进行位姿估计了。通过 Frame → Feature → MapPoint 这条路径，就能够获得 3D-2D 对应关系。

    // 普通帧： Frame 与 Feature 双向关联，Feature 单向关联 MapPoint，用于前端位姿估计。
    // 关键帧： 再建立 MapPoint 到 Feature 的反向关联，用于后端 BA 优化。

    LOG(INFO) << "Find " << num_good_pts << " in the last image.";
    return num_good_pts;
}

bool Frontend::StereoInit() {
    int num_features_left = DetectFeatures();
    int num_coor_features = FindFeaturesInRight();//左右图像匹配
    if (num_coor_features < num_features_init_) { //判断匹配数量是否足够
        return false;
    }

    bool build_map_success = BuildInitMap();    //建立初始三维地图（核心）
    if (build_map_success) {
        status_ = FrontendStatus::TRACKING_GOOD;
        if (viewer_) {                                //如果可视化模块存在
            viewer_->AddCurrentFrame(current_frame_); //向可视化模块提供当前帧
            viewer_->UpdateMap();                       //	通知可视化模块更新地图数据
        }
        return true;
    }
    return false;
}

int Frontend::DetectFeatures() {
    cv::Mat mask(current_frame_->left_img_.size(), CV_8UC1, 255);
    for (auto &feat : current_frame_->features_left_) {
        cv::rectangle(mask, feat->position_.pt - cv::Point2f(10, 10),
                      feat->position_.pt + cv::Point2f(10, 10), 0, cv::FILLED);
    }

    std::vector<cv::KeyPoint> keypoints;
    gftt_->detect(current_frame_->left_img_, keypoints, mask);
    int cnt_detected = 0;
    for (auto &kp : keypoints) {
        current_frame_->features_left_.push_back(
            Feature::Ptr(new Feature(current_frame_, kp)));
        cnt_detected++;
    }

    LOG(INFO) << "Detect " << cnt_detected << " new features";
    return cnt_detected;
}

int Frontend::FindFeaturesInRight() {
    // use LK flow to estimate points in the right image
    std::vector<cv::Point2f> kps_left, kps_right;
    for (auto &kp : current_frame_->features_left_) {
        kps_left.push_back(kp->position_.pt);
        auto mp = kp->map_point_.lock();
        if (mp) {
            // use projected points as initial guess
            auto px =
                camera_right_->world2pixel(mp->pos_, current_frame_->Pose());
            kps_right.push_back(cv::Point2f(px[0], px[1]));
        } else {
            // use same pixel in left iamge
            kps_right.push_back(kp->position_.pt);
        }
    }

    std::vector<uchar> status;
    Mat error;
    cv::calcOpticalFlowPyrLK(
        current_frame_->left_img_, current_frame_->right_img_, kps_left,
        kps_right, status, error, cv::Size(11, 11), 3,
        cv::TermCriteria(cv::TermCriteria::COUNT + cv::TermCriteria::EPS, 30,
                         0.01),
        cv::OPTFLOW_USE_INITIAL_FLOW);

    int num_good_pts = 0;
    for (size_t i = 0; i < status.size(); ++i) {
        if (status[i]) {
            cv::KeyPoint kp(kps_right[i], 7);
            Feature::Ptr feat(new Feature(current_frame_, kp));
            feat->is_on_left_image_ = false;
            current_frame_->features_right_.push_back(feat);
            num_good_pts++;
        } else {
            current_frame_->features_right_.push_back(nullptr);
        }
    }
    LOG(INFO) << "Find " << num_good_pts << " in the right image.";
    return num_good_pts;
}

bool Frontend::BuildInitMap() {
    current_frame_->SetKeyFrame();
    std::vector<SE3> poses{camera_left_->pose(), camera_right_->pose()};
    size_t cnt_init_landmarks = 0;
    for (size_t i = 0; i < current_frame_->features_left_.size(); ++i) {
        if (current_frame_->features_right_[i] == nullptr) continue;
        // create map point from triangulation
        std::vector<Vec3> points{
            camera_left_->pixel2camera(
                Vec2(current_frame_->features_left_[i]->position_.pt.x,
                     current_frame_->features_left_[i]->position_.pt.y)),
            camera_right_->pixel2camera(
                Vec2(current_frame_->features_right_[i]->position_.pt.x,
                     current_frame_->features_right_[i]->position_.pt.y))};
        Vec3 pworld = Vec3::Zero();

        if (triangulation(poses, points, pworld) && pworld[2] > 0) {
            auto new_map_point = MapPoint::CreateNewMappoint();
            new_map_point->reference_kf_id_ = current_frame_->keyframe_id_;
            new_map_point->SetPos(pworld);
            new_map_point->AddObservation(current_frame_->features_left_[i]);
            new_map_point->AddObservation(current_frame_->features_right_[i]);
            
            current_frame_->features_left_[i]->map_point_ = new_map_point;
            current_frame_->features_right_[i]->map_point_ = new_map_point;
            cnt_init_landmarks++;
            map_->InsertMapPoint(new_map_point);
        }
    }

    // 保存初始关键帧的回环特征
    ComputeLoopDescriptors();
    map_->InsertKeyFrame(current_frame_);
    // 记录第一张关键帧
    last_keyframe_ = current_frame_;
    backend_->UpdateMap();

    LOG(INFO) << "Initial map created with " << cnt_init_landmarks
              << " map points";

    return true;
}

bool Frontend::Reset() {
    LOG(INFO) << "Reset is not implemented. ";
    return true;
}


void Frontend::ComputeLoopDescriptors() {

    auto frame = current_frame_;

    frame->loop_keypoints_.clear();
    frame->loop_descriptors_.release();
    frame->loop_mappoint_ids_.clear();

    // 临时保存地图点ID
    std::vector<unsigned long> mappoint_ids;

    // 1. 遍历已有的左目特征点
    for (const auto& feat : frame->features_left_) {

        auto mp = feat->map_point_.lock();

        // 只使用已经关联三维地图点的特征
        if (!mp)
            continue;

        cv::KeyPoint kp = feat->position_;

        // ORB描述子的邻域大小
        kp.size = 31.0f;
        kp.octave = 0;

        // 第一版暂时使用固定方向
        kp.angle = 0.0f;

        // 使用class_id记录原始索引
        kp.class_id = static_cast<int>(
            mappoint_ids.size()
        );

        frame->loop_keypoints_.push_back(kp);

        mappoint_ids.push_back(mp->id_);
    }

    if (frame->loop_keypoints_.empty())
        return;

    // 2. 在已有特征点的位置计算ORB描述子
    orb_->compute(
        frame->left_img_,
        frame->loop_keypoints_,
        frame->loop_descriptors_
    );

    // 3. 恢复描述子与地图点ID的对应关系
    for (const auto& kp : frame->loop_keypoints_) {

        frame->loop_mappoint_ids_.push_back(
            mappoint_ids.at(kp.class_id)
        );
    }

    LOG(INFO) << "[Loop] Keyframe "
              << frame->keyframe_id_
              << ", ORB descriptors: "
              << frame->loop_descriptors_.rows;
}


void Frontend::DetectLoop() {

    auto current = current_frame_;

    // 如果之前发生过回环
    if (!loop_constraints_.empty()) {

        unsigned long last_loop_id =
            loop_constraints_.back().to_id;

        // 回环冷却机制
        if (current->keyframe_id_ - last_loop_id
            < loop_cooldown_) {

            return;
        }
    }   

    std::vector<cv::DMatch> best_matches;

    if (current->loop_descriptors_.empty())
        return;

    // 排除最近30张关键帧
    const unsigned long min_interval = 30;

    if (current->keyframe_id_ < min_interval)
        return;

    // 获取全部历史关键帧
    auto keyframes = map_->GetAllKeyFrames();

    cv::BFMatcher matcher(cv::NORM_HAMMING);//使用汉明距离进行 KNN 匹配

    Frame::Ptr best_frame = nullptr;

    int best_match_count = 0;

    // 1. 遍历历史关键帧
    for (const auto& item : keyframes) {

        auto candidate = item.second;

        bool repeated_loop = false;

        for (const auto& constraint : loop_constraints_) {

            unsigned long current_id =
                current->keyframe_id_;

            unsigned long candidate_id =
                candidate->keyframe_id_;

            //本次当前关键帧与之前发生回环时的当前关键帧之间的 ID 差距
            unsigned long diff_current =
                current_id > constraint.to_id   //constraint.to_id:之前成功回环时的当前关键帧 ID
                ? current_id - constraint.to_id
                : constraint.to_id - current_id;

            //本次历史候选关键帧与之前回环的历史关键帧之间的 ID 差距
            unsigned long diff_candidate =
                candidate_id > constraint.from_id
                ? candidate_id - constraint.from_id //constraint.from_id:之前成功回环时的当前关键帧 ID
                : constraint.from_id - candidate_id;

            if (diff_current <= 30 &&
                diff_candidate <= 10) {

                repeated_loop = true;

                break;
            }
        }

        if (repeated_loop)
            continue;

        // 排除当前帧和最近的关键帧
        if (candidate->keyframe_id_ >
            current->keyframe_id_ - min_interval) {
            continue;
        }

        if (candidate->loop_descriptors_.rows < 2)
            continue;

        // 2. KNN匹配
        std::vector<std::vector<cv::DMatch>> matches;

        matcher.knnMatch(
            current->loop_descriptors_,
            candidate->loop_descriptors_,
            matches,
            2
        );

        // 3. Lowe Ratio Test
        int good_matches = 0;

        std::vector<cv::DMatch> good_match_list;

        for (const auto& m : matches) {

            if (m.size() < 2)
                continue;

            if (m[0].distance < 0.75f * m[1].distance &&
                m[0].distance < 60) {

                good_matches++;
                good_match_list.push_back(m[0]);
            }
        }

        // 4. 更新最佳候选
        if (good_matches > best_match_count) {

            best_match_count = good_matches;

            best_frame = candidate;

            best_matches = good_match_list;
        }
    }

    if (best_frame) {
    LOG(INFO) << "[Loop Search] Current KF: "
              << current->keyframe_id_
              << ", Historical KF: "
              << best_frame->keyframe_id_
              << ", Good matches: "
              << best_match_count;
    }   

    //最佳历史关键帧到这里检索完毕

    // 5. 输出最佳回环候选(最佳历史关键帧,有效匹配数量最多，且至少25组)
    if (best_frame && best_match_count >= 25) {

        
        // PnP-RANSAC几何验证
        SE3 loop_pose;

        auto t1 = std::chrono::steady_clock::now();

        bool loop_success = VerifyLoop(
            current,
            best_frame,
            best_matches,
            loop_pose   //	输出：PnP 计算出的当前相机位姿
        );

        auto t2 = std::chrono::steady_clock::now();

        std::chrono::duration<double> time_used = t2 - t1;

        LOG(INFO) << "[Loop] VerifyLoop cost time: "
                << time_used.count() * 1000
                << " ms";

        if (loop_success) {

            // 获取原来的跟踪位姿
            SE3 tracking_pose = current->Pose();

            // 比较两次估计得到的相机中心
            Vec3 tracking_center =
                tracking_pose.inverse().translation();

            Vec3 loop_center =
                loop_pose.inverse().translation();

            double translation_error =
                (tracking_center - loop_center).norm();

            // 计算旋转差异
            double rotation_error =
                (loop_pose.so3() *
                tracking_pose.so3().inverse()).log().norm();

            LOG(INFO) << "[Loop] Tracking Pose:\n"
                    << tracking_pose.matrix();

            LOG(INFO) << "[Loop] PnP Pose:\n"
                    << loop_pose.matrix();

            LOG(INFO) << "[Loop] Translation difference: "
                    << translation_error << " m";

            LOG(INFO) << "[Loop] Rotation difference: "
                    << rotation_error * 180.0 /
                        3.141592653589793
                    << " degrees";

            
            // 创建本次回环约束
            PoseGraphConstraint new_ loop;

            new_loop.from_id =
                best_frame->keyframe_id_;

            new_loop.to_id =
                current->keyframe_id_;

            // 保存历史关键帧到当前关键帧的相对位姿
            new_loop.relative_pose =
                loop_pose * best_frame->Pose().inverse();

            // 保存位姿图优化结果
            std::map<unsigned long, SE3> old_poses;

            std::map<unsigned long, SE3> optimized_poses;

            bool pgo_success = OptimizePoseGraph(
                new_loop,       //输入：本次新增回环约束
                old_poses,      //输出：所有关键帧优化前的位姿
                optimized_poses //输出：所有关键帧优化后的位姿
            );

            if (pgo_success) {

                // 当前关键帧原来的位姿
                SE3 old_pose = current->Pose();

                // 当前关键帧优化后的位姿
                SE3 new_pose =
                    optimized_poses.at(current->keyframe_id_);

                // 相机中心
                Vec3 old_center =
                    old_pose.inverse().translation();

                Vec3 new_center =
                    new_pose.inverse().translation();

                LOG(INFO) << "[PGO] Old Pose:\n"
                        << old_pose.matrix();

                LOG(INFO) << "[PGO] Optimized Pose:\n"
                        << new_pose.matrix();

                LOG(INFO) << "[PGO] Position correction: "
                        << (new_center - old_center).norm()
                        << " m";

                // // 输出所有关键帧的位置校正量
                // for (const auto& item : optimized_poses) {

                //     LOG(INFO) << "[PGO] KF "
                //             << item.first
                //             << ", Optimized center: "
                //             << item.second.inverse()
                //                     .translation().transpose();
                // }

                bool correction_success = ApplyLoopCorrection(
                    old_poses,
                    optimized_poses
                );

                if (correction_success) {

                // 地图校正成功后，正式保存回环边
                loop_constraints_.push_back(new_loop);

                LOG(INFO) << "[Loop] Loop correction completed.";

                LOG(INFO) << "[Loop] Saved constraint: "
                        << new_loop.from_id
                        << " -> "
                        << new_loop.to_id;

                LOG(INFO) << "[Loop] Total saved loop constraints: "
                        << loop_constraints_.size();

            } else {

                LOG(WARNING) << "[Loop] Loop correction failed.";
            }
            }

        }

    }
}


bool Frontend::VerifyLoop(
    Frame::Ptr current,
    Frame::Ptr candidate,
    const std::vector<cv::DMatch>& matches,
    SE3& loop_pose) {

    // 1. 获取所有地图点
    auto landmarks = map_->GetAllMapPoints();

    // 2. 准备PnP所需要的3D-2D数据
    std::vector<cv::Point3f> points_3d;
    std::vector<cv::Point2f> points_2d;

    // 保存实际参与PnP的匹配关系
    std::vector<cv::DMatch> valid_matches;

    // 防止同一个地图点被重复使用
    std::unordered_set<unsigned long> used_ids;

    // 优先保留描述子距离较小的匹配
    auto sorted_matches = matches;

    std::sort(
        sorted_matches.begin(),
        sorted_matches.end(),
        [](const cv::DMatch& a, const cv::DMatch& b) {
            return a.distance < b.distance;
        });

    for (const auto& match : sorted_matches) {

        // 当前帧特征点索引
        int current_idx = match.queryIdx;

        // 历史帧特征点索引
        int candidate_idx = match.trainIdx;

        // 获取历史特征点对应的地图点ID
        unsigned long mp_id =
            candidate->loop_mappoint_ids_[candidate_idx];

        // 在地图中查找对应的地图点
        auto it = landmarks.find(mp_id);

        if (it == landmarks.end())
            continue;

        auto mp = it->second;

        if (!mp)
            continue;

        // 获取地图点的三维世界坐标
        Vec3 pos = mp->Pos();

        if (!pos.allFinite())
            continue;

        // 排除重复的三维地图点
        if (!used_ids.insert(mp_id).second)
            continue;

        points_3d.emplace_back(
            pos[0], pos[1], pos[2]);

        // 获取当前帧的二维像素坐标
        points_2d.push_back(
            current->loop_keypoints_[current_idx].pt);

        valid_matches.push_back(match);
    }

    // 3. 检查有效3D-2D对应数量
    if (points_3d.size() < 25) {

        LOG(INFO) << "[Loop Rejected] "
                  << "Not enough 3D-2D matches: "
                  << points_3d.size();

        return false;
    }

    // 4. 构建相机内参矩阵
    cv::Mat K = (cv::Mat_<double>(3, 3) <<
        camera_left_->fx_, 0, camera_left_->cx_,
        0, camera_left_->fy_, camera_left_->cy_,
        0, 0, 1
    );

    cv::Mat rvec, tvec;
    cv::Mat inliers;

    // 5. 使用PnP-RANSAC估计当前帧位姿
    bool success = cv::solvePnPRansac(
        points_3d,
        points_2d,
        K,
        cv::Mat(),
        rvec,
        tvec,
        false,
        200,
        3.0,
        0.99,
        inliers,
        cv::SOLVEPNP_EPNP
    );

    if (!success) {

        LOG(INFO) << "[Loop Rejected] PnP failed.";

        return false;
    }

    // 6. 检查PnP内点数量和比例
    int num_inliers = inliers.rows;

    double inlier_ratio =
        static_cast<double>(num_inliers) /
        points_3d.size();

    LOG(INFO) << "[Loop PnP] Current KF: "
              << current->keyframe_id_
              << ", Historical KF: "
              << candidate->keyframe_id_
              << ", Inliers: "
              << num_inliers << "/"
              << points_3d.size()
              << ", Ratio: "
              << inlier_ratio;

    bool loop_valid =
    num_inliers >= 20 && inlier_ratio >= 0.6;

    // 7. 将PnP旋转向量转换为旋转矩阵
    cv::Mat R;
    cv::Rodrigues(rvec, R);

    // OpenCV旋转矩阵转换为Eigen
    Mat33 rotation;

    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            rotation(i, j) = R.at<double>(i, j);
        }
    }

    Vec3 translation(
        tvec.at<double>(0),
        tvec.at<double>(1),
        tvec.at<double>(2)
    );

    // 左相机坐标系下的PnP位姿
    SE3 pnp_pose(SO3(rotation), translation);

    // 转换为Frame所使用的位姿约定
    loop_pose = camera_left_->pose().inverse()
                * pnp_pose;

    // 8. 保存RANSAC筛选后的内点匹配
    std::vector<cv::DMatch> inlier_matches;

    for (int i = 0; i < inliers.rows; i++) {

        int idx = inliers.at<int>(i, 0);

        inlier_matches.push_back(
            valid_matches[idx]);
    }

    cv::Mat match_image;

    cv::drawMatches(
        current->left_img_,
        current->loop_keypoints_,
        candidate->left_img_,
        candidate->loop_keypoints_,
        inlier_matches,
        match_image,
        cv::Scalar::all(-1),
        cv::Scalar::all(-1),
        std::vector<char>(),
        cv::DrawMatchesFlags::NOT_DRAW_SINGLE_POINTS
    );

    std::string filename =
    "./results/loop_" +
    std::to_string(current->keyframe_id_) + "_" +
    std::to_string(candidate->keyframe_id_) +
    "_inliers_" +
    (loop_valid ? "accepted" : "rejected") +
    ".png";

    cv::imwrite(filename, match_image);


    if (!loop_valid) {

    LOG(INFO) << "[Loop Rejected] "
              << "Insufficient PnP inliers.";

    return false;
    }

    LOG(INFO) << "[Loop Verified] Current KF: "
              << current->keyframe_id_
              << ", Historical KF: "
              << candidate->keyframe_id_;

    return true;

}


bool Frontend::OptimizePoseGraph(
    const PoseGraphConstraint& new_loop,
    std::map<unsigned long, SE3>& old_poses,
    std::map<unsigned long, SE3>& optimized_poses) {

    optimized_poses.clear();
    old_poses.clear();
    // ========================================
    // 1. 获取所有关键帧
    // ========================================

    auto keyframes = map_->GetAllKeyFrames();

    if (keyframes.size() < 2)
        return false;

    // 保存原始位姿
    // std::map会按照关键帧ID自动排序
    // std::map<unsigned long, SE3> old_poses;

    for (const auto& item : keyframes) {

        old_poses.emplace(
            item.first,
            item.second->Pose()
        );
    }

    unsigned long current_id = new_loop.to_id;

    unsigned long candidate_id = new_loop.from_id;

    if (old_poses.count(current_id) == 0 ||
        old_poses.count(candidate_id) == 0 ||
        current_id == candidate_id) {

        return false;
    }

    // ========================================
    // 2. 创建g2o优化器
    // ========================================

    typedef g2o::BlockSolver<
        g2o::BlockSolverTraits<6, 6>
    > BlockSolverType;

    typedef g2o::LinearSolverEigen<
    BlockSolverType::PoseMatrixType
    > LinearSolverType;

    auto solver =
        new g2o::OptimizationAlgorithmLevenberg(
            std::make_unique<BlockSolverType>(
                std::make_unique<LinearSolverType>()
            )
        );

    g2o::SparseOptimizer optimizer;

    optimizer.setAlgorithm(solver);

    optimizer.setVerbose(true);

    // 保存关键帧ID与顶点指针的对应关系
    std::map<unsigned long, VertexPose*> vertices;

    // ========================================
    // 3. 添加全部位姿顶点
    // ========================================

    int vertex_id = 0;

    for (const auto& item : old_poses) {

        VertexPose* vertex = new VertexPose();

        vertex->setId(vertex_id++);

        vertex->setEstimate(item.second);

        // 固定第一张关键帧
        if (item.first == old_poses.begin()->first) {
            vertex->setFixed(true);
        }

        optimizer.addVertex(vertex);

        vertices.emplace(item.first, vertex);
    }

    // ========================================
    // 4. 添加已经保存的普通帧间边
    // ========================================

    int edge_id = 0;
    int odom_edges = 0;

    for (const auto& constraint : odometry_constraints_) {

        unsigned long id_i = constraint.from_id;
        unsigned long id_j = constraint.to_id;

        if (vertices.count(id_i) == 0 ||
            vertices.count(id_j) == 0) {

            LOG(WARNING) << "[PGO] Missing odometry vertex.";

            return false;
        }

        EdgePoseGraph* edge = new EdgePoseGraph();

        edge->setId(edge_id++);

        edge->setVertex(0, vertices.at(id_i));

        edge->setVertex(1, vertices.at(id_j));

        // 使用之前保存的测量值
        edge->setMeasurement(
            constraint.relative_pose
        );

        edge->setInformation(
            Eigen::Matrix<double, 6, 6>::Identity()
        );

        optimizer.addEdge(edge);

        odom_edges++;
    }

    // ========================================
    // 5. 添加历史回环边和本次回环边
    // ========================================

    // 复制历史回环约束
    std::vector<PoseGraphConstraint> all_loops =
        loop_constraints_;

    // 加入本次待验证的回环约束
    all_loops.push_back(new_loop);

    int loop_edges = 0;

    // 用于记录本次回环边
    EdgePoseGraph* loop_edge = nullptr;

    // 保存所有回环边，用于检查优化残差
    std::vector<EdgePoseGraph*> loop_edge_list;

    for (size_t i = 0; i < all_loops.size(); ++i) {

        const auto& constraint = all_loops[i];

        unsigned long id_i = constraint.from_id;
        unsigned long id_j = constraint.to_id;

        if (vertices.count(id_i) == 0 ||
            vertices.count(id_j) == 0) {

            LOG(WARNING) << "[PGO] Missing loop vertex.";

            return false;
        }

        EdgePoseGraph* edge = new EdgePoseGraph();

        edge->setId(edge_id++);

        edge->setVertex(0, vertices.at(id_i));

        edge->setVertex(1, vertices.at(id_j));

        edge->setMeasurement(
            constraint.relative_pose
        );

        // 暂时保持原来的回环边权重
        edge->setInformation(
            Eigen::Matrix<double, 6, 6>::Identity()
            * 10.0
        );

        optimizer.addEdge(edge);

        loop_edge_list.push_back(edge);

        loop_edges++;

        // 最后一条边就是本次新增的回环边
        if (i == all_loops.size() - 1) {

            loop_edge = edge;
        }
    }

    LOG(INFO) << "[PGO] Vertices: "
            << vertices.size();

    LOG(INFO) << "[PGO] Odometry edges: "
            << odom_edges;

    LOG(INFO) << "[PGO] Loop edges: "
            << loop_edges;

    // ========================================
    // 6. 执行位姿图优化
    // ========================================

    optimizer.initializeOptimization();

    optimizer.computeActiveErrors();

    double chi2_before = optimizer.activeChi2();

    double loop_error_before =
        loop_edge->error().norm();

    auto t1 = std::chrono::steady_clock::now();

    int iterations = optimizer.optimize(5);

    auto t2 = std::chrono::steady_clock::now();

    std::chrono::duration<double> time_used =
        t2 - t1;


    // 检查优化器是否正常执行
    if (iterations <= 0)
        return false;

    // 重新计算优化后的残差
    optimizer.computeActiveErrors();

    // 先定义 chi2_after
    double chi2_after = optimizer.activeChi2();

    double loop_error_after =
        loop_edge->error().norm();

    // 再检查优化结果
    if (!std::isfinite(chi2_before) ||
        !std::isfinite(chi2_after) ||
        chi2_after > chi2_before + 1e-12) {

        LOG(WARNING) << "[PGO] Invalid optimization result.";

        return false;
    }

    LOG(INFO) << "[PGO] Chi2 before: "
            << chi2_before;

    LOG(INFO) << "[PGO] Chi2 after: "
            << chi2_after;

    LOG(INFO) << "[PGO] Loop error before: "
            << loop_error_before;

    LOG(INFO) << "[PGO] Loop error after: "
            << loop_error_after;

    // 输出每一条回环边优化后的残差
    for (size_t i = 0; i < loop_edge_list.size(); ++i) {

        const auto& constraint = all_loops[i];

        double error =
            loop_edge_list[i]->error().norm();

        if (!std::isfinite(error)) {

            LOG(WARNING) << "[PGO] Invalid loop error.";

            return false;
        }

        LOG(INFO) << "[PGO] Loop residual: "
                << constraint.from_id
                << " -> "
                << constraint.to_id
                << ", Error: "
                << error;
    }

    LOG(INFO) << "[PGO] Cost time: "
            << time_used.count() * 1000
            << " ms";

    // ========================================
    // 7. 保存优化后的位姿
    // ========================================

    for (const auto& item : vertices) {

        unsigned long kf_id = item.first;

        SE3 new_pose = item.second->estimate();

        optimized_poses.emplace(kf_id, new_pose);
    }

    // 保存优化前后的轨迹
    std::string prefix =
        "./results/pgo_" +
        std::to_string(current_id) + "_" +
        std::to_string(candidate_id);

    // 创建两个OBJ文件
    std::ofstream old_file(prefix + "_before.obj");
    std::ofstream new_file(prefix + "_after.obj");

    if (old_file && new_file) {

        old_file << std::setprecision(10);
        new_file << std::setprecision(10);

        // 1. 保存优化前的相机中心
        for (const auto& item : old_poses) {

            Vec3 center =
                item.second.inverse().translation();

            old_file << "v "
                    << center[0] << " "
                    << center[1] << " "
                    << center[2] << "\n";
        }

        // 2. 保存优化后的相机中心
        for (const auto& item : optimized_poses) {

            Vec3 center =
                item.second.inverse().translation();

            new_file << "v "
                    << center[0] << " "
                    << center[1] << " "
                    << center[2] << "\n";
        }

        // 3. 将相邻关键帧连接起来
        for (size_t i = 1; i < old_poses.size(); ++i) {

            old_file << "l "
                    << i << " " << i + 1 << "\n";

            new_file << "l "
                    << i << " " << i + 1 << "\n";
        }

        old_file.close();
        new_file.close();

        LOG(INFO) << "[PGO] Trajectories saved: "
                << prefix;

    } else {

        LOG(WARNING) << "[PGO] Failed to save trajectories.";
    }



    // 注意：这里没有调用Frame::SetPose()

    return true;
}


bool Frontend::ApplyLoopCorrection(
    const std::map<unsigned long, SE3>& old_poses,
    const std::map<unsigned long, SE3>& optimized_poses) {

    // 1. 获取全部关键帧和地图点
    auto keyframes = map_->GetAllKeyFrames();
    auto landmarks = map_->GetAllMapPoints();

    // 检查所有关键帧是否都有合法的新旧位姿
    for (const auto& item : keyframes) {

        unsigned long kf_id = item.first;

        auto old_it = old_poses.find(kf_id);
        auto new_it = optimized_poses.find(kf_id);

        if (old_it == old_poses.end() ||
            new_it == optimized_poses.end() ||
            !old_it->second.matrix().allFinite() ||
            !new_it->second.matrix().allFinite()) {

            LOG(WARNING) << "[Loop Correction] Invalid pose.";

            return false;
        }
    }

    // 2. 记录当前帧正在观测的地图点
    std::unordered_set<unsigned long> current_visible_ids;

    for (const auto& feat : current_frame_->features_left_) {

        auto mp = feat->map_point_.lock();

        if (mp) {
            current_visible_ids.insert(mp->id_);
        }
    }

    // 暂存校正后的地图点
    std::map<unsigned long, Vec3> corrected_points;

    // 3. 计算全部地图点的新世界坐标
    for (const auto& item : landmarks) {

        auto mp = item.second;

        if (!mp)
            continue;

        // 默认使用创建该点的关键帧
        unsigned long ref_id = mp->reference_kf_id_;

        // 当前帧正在观测的点优先跟随当前帧
        if (current_visible_ids.count(mp->id_) > 0) {

            ref_id = current_frame_->keyframe_id_;
        }

        auto old_it = old_poses.find(ref_id);
        auto new_it = optimized_poses.find(ref_id);

        if (old_it == old_poses.end() ||
            new_it == optimized_poses.end()) {

            LOG(WARNING) << "[Loop Correction] "
                         << "Missing reference KF for point "
                         << mp->id_;

            return false;
        }

        const SE3& old_pose = old_it->second;
        const SE3& new_pose = new_it->second;

        Vec3 old_pos = mp->Pos();

        // Pc = Tcw_old * Pw_old
        Vec3 pos_camera = old_pose * old_pos;

        // Pw_new = Twc_new * Pc
        Vec3 new_pos =
            new_pose.inverse() * pos_camera;

        if (!new_pos.allFinite()) {

            LOG(WARNING) << "[Loop Correction] Invalid point.";

            return false;
        }

        corrected_points.emplace(mp->id_, new_pos);
    }

    // 4. 全部结果检查通过后，写回地图点
    for (const auto& item : corrected_points) {

        landmarks.at(item.first)->SetPos(
            item.second
        );
    }

    // 5. 写回全部关键帧位姿
    for (const auto& item : keyframes) {

        unsigned long kf_id = item.first;

        item.second->SetPose(
            optimized_poses.at(kf_id)
        );
    }

    // 6. 记录本次回环校正状态
    loop_corrected_this_frame_ = true;


    LOG(INFO) << "[Loop Correction] Updated keyframes: "
              << keyframes.size();

    LOG(INFO) << "[Loop Correction] Updated map points: "
              << corrected_points.size();

    return true;
}

void Frontend::AddOdometryConstraint() {

    // 如果上一张关键帧存在
    if (last_keyframe_) {

        PoseGraphConstraint constraint;

        constraint.from_id =
            last_keyframe_->keyframe_id_;

        constraint.to_id =
            current_frame_->keyframe_id_;

        SE3 Ti = last_keyframe_->Pose();

        SE3 Tj = current_frame_->Pose();

        // 保存相对位姿测量值
        constraint.relative_pose =
            Tj * Ti.inverse();

        odometry_constraints_.push_back(
            constraint
        );

        LOG(INFO) << "[PGO] Saved odometry constraint: "
                  << constraint.from_id
                  << " -> "
                  << constraint.to_id
                  << ", Total: "
                  << odometry_constraints_.size();
    }

    // 更新上一张关键帧
    last_keyframe_ = current_frame_;
}

}  // namespace myslam