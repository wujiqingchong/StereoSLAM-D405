# StereoSLAM-D405

**基于 C++ 与 RealSense D405 的实时双目视觉 SLAM 系统**

## 项目简介 | Introduction

本项目实现了一套支持实时双目视觉定位、稀疏三维建图、局部地图优化、多次回环检测及全局地图校正的视觉 SLAM 系统。

系统采用 C++17 开发，接入 Intel RealSense D405 双目相机，并在 Windows 平台完成工程部署与真实室内场景测试。

## 运行效果 | Demo

<p align="center">
    <img src="assets/Video_Project.gif" width="800">
        <br>
    <em>RealSense D405 实时定位与三维建图演示</em>
</p>

<p align="center">
    <img src="assets/map_blender.png" width="800">
        <br>
    <em>blender 建模结果与相机轨迹演示</em>
</p>



## 核心功能 | Features

- **实时双目视觉定位**：支持 RealSense D405 实时图像采集与六自由度相机位姿估计。
- **稀疏三维建图**：基于双目特征匹配与三角测量，实现关键帧管理及地图点构建。
- **局部地图优化**：基于滑动窗口 BA，实现相机位姿与三维地图点的联合优化。
- **回环检测**：基于 ORB 描述子匹配与 PnP-RANSAC，实现历史场景检索及几何验证。
- **全局位姿图优化**：支持历史回环约束管理、多次回环联合优化及全局地图校正。
- **多线程协同**：实现前端跟踪、后端优化与实时可视化之间的数据同步。
- **实时可视化与地图导出**：支持三维地图、相机位姿、特征点显示，以及 PLY、OBJ 格式导出。

## 系统架构 | System Architecture

```mermaid
flowchart TD
    A[RealSense D405 双目相机] --> B[图像采集]

    B --> C

    subgraph Frontend[视觉前端]
        C[特征提取与光流跟踪]
        C --> D[相机位姿估计]
        D --> E[关键帧选择]
        E --> F[双目三角化]
    end

    subgraph Backend[优化后端]
        H[活跃关键帧与地图点]
        H --> I[局部 BA 优化]
    end

    subgraph LoopClosure[回环检测与校正]
        L[ORB 特征匹配]
        L --> M[PnP-RANSAC 几何验证]
        M --> N[全局位姿图优化 PGO]
        N --> O[全局地图校正]
    end

    F --> G[Map 地图管理]
    G --> H
    I --> G

    E --> L
    O --> G

    G --> P[Pangolin 实时可视化]
    G --> Q[地图与轨迹导出]
```

系统采用视觉前端、优化后端和可视化三线程架构，通过互斥锁、条件变量及数据快照机制实现共享地图的数据同步。回环检测与全局地图校正集成在关键帧处理流程中。

## 技术路线 | Technical Approach

| 模块 | 技术方案 |
|---|---|
| 数据采集 | RealSense SDK 2.0 |
| 特征提取 | GFTT |
| 特征跟踪 | 金字塔 LK 光流 |
| 位姿预测 | 恒速运动模型 |
| 前端位姿优化 | SE(3) Pose-only Optimization |
| 三维建图 | 双目三角测量 |
| 后端优化 | Sliding Window Bundle Adjustment |
| 回环候选检索 | ORB + KNN + Lowe Ratio Test |
| 回环几何验证 | PnP-RANSAC |
| 全局轨迹优化 | Pose Graph Optimization |
| 多线程同步 | Mutex、Condition Variable、Atomic |
| 三维可视化 | Pangolin、OpenGL |

## 主要扩展工作 | Development Highlights

在原始视觉里程计框架基础上，主要完成以下扩展：

- 接入 RealSense D405 实时双目相机，完成从离线数据集到真实硬件的适配。
- 实现完整的回环检测、几何验证、位姿图优化及地图校正流程。
- 实现普通位姿约束与历史回环约束管理，支持多次回环联合优化。
- 改进前后端线程同步机制与可视化数据快照机制。
- 实现稀疏地图、关键帧相机模型及优化前后轨迹的导出。
- 完成 Windows 平台下 C++ 工程构建、第三方库集成与真实场景测试。


## 开发环境 | Dependencies

- C++17
- Windows / MSYS2 / MinGW-w64
- CMake
- OpenCV
- Eigen
- Sophus
- g2o
- Pangolin
- librealsense
- Boost
- Glog / Gflags

## 编译与运行 | Build & Run

安装相关依赖并配置 CMake 路径后，执行：

```powershell
cmake -S . -B build -G "MinGW Makefiles"
cmake --build build -j8
```

运行系统：

```powershell
.\bin\run_kitti_stereo.exe --config_file=./config/default.yaml
```

## 参考与致谢 | Acknowledgements

本项目基于高翔《视觉 SLAM 十四讲（第二版）》第13章工程进行扩展与二次开发。

- [slambook2](https://github.com/gaoxiang12/slambook2)
- [OpenCV](https://github.com/opencv/opencv)
- [g2o](https://github.com/RainerKuemmerle/g2o)
- [Sophus](https://github.com/strasdat/Sophus)
- [Pangolin](https://github.com/stevenlovegrove/Pangolin)
- [librealsense](https://github.com/IntelRealSense/librealsense)

本项目保留原始工程的版权声明，并遵循相关开源许可证要求。