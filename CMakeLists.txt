
cmake_minimum_required(VERSION 3.16)
project(myslam)

set(CMAKE_BUILD_TYPE Release)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(CMAKE_CXX_FLAGS "-Wall")
set(CMAKE_CXX_FLAGS_RELEASE "-O3")


set(EXECUTABLE_OUTPUT_PATH ${PROJECT_SOURCE_DIR}/bin)
set(LIBRARY_OUTPUT_PATH ${PROJECT_SOURCE_DIR}/lib)

# 第三方库搜索路径
list(APPEND CMAKE_PREFIX_PATH
    "D:/MinGW_W64/ucrt64"
    "D:/DYX_PyProject/C++_study/Pangolin-install"
)

# 避免找到 Anaconda 中的库
list(APPEND CMAKE_IGNORE_PREFIX_PATH
    "D:/Anaconda"
    "D:/Anaconda/Library"
)

############### dependencies ######################

# Eigen
include_directories(
    "D:/DYX_PyProject/C++_study/eigen-5.0.1/eigen-5.0.1"
)

# OpenCV
set(OpenCV_DIR "D:/OpenCv/install-mingw")
find_package(OpenCV 4.9 CONFIG REQUIRED)
include_directories(${OpenCV_INCLUDE_DIRS})

# Pangolin
find_package(Pangolin CONFIG REQUIRED)
include_directories(${Pangolin_INCLUDE_DIRS})

# OpenGL
find_package(OpenGL REQUIRED)
find_package(GLEW REQUIRED)

# Sophus
include_directories("D:/DYX_PyProject/C++_study/Sophus")

# g2o
set(g2o_DIR
    "D:/DYX_PyProject/C++_study/g2o-install/lib/cmake/g2o"
)
find_package(g2o CONFIG REQUIRED)

# glog
find_package(glog CONFIG REQUIRED)

# gtest
find_package(GTest CONFIG REQUIRED)

# gflags
set(GFLAGS_USE_TARGET_NAMESPACE TRUE)
find_package(gflags CONFIG REQUIRED)

# Threads
find_package(Threads REQUIRED)

# OpenMP
find_package(OpenMP REQUIRED)

# RealSense SDK
set(REALSENSE_ROOT
    "D:/Realsense_D405/RealSense SDK 2.0"
)

include_directories(
    "${REALSENSE_ROOT}/include"
)

############### third party libraries ############

set(THIRD_PARTY_LIBS
    ${OpenCV_LIBS}

    ${Pangolin_LIBRARIES}
    OpenGL::GL
    OpenGL::GLU
    GLEW::GLEW

    g2o::core
    g2o::stuff
    g2o::types_sba
    g2o::solver_dense
    g2o::solver_eigen

    GTest::gtest
    GTest::gtest_main

    glog::glog
    gflags::gflags

    Threads::Threads
    OpenMP::OpenMP_CXX
)

list(APPEND THIRD_PARTY_LIBS
    "${REALSENSE_ROOT}/lib/x64/realsense2.lib"
)

enable_testing()

############### source and test ##################

include_directories(${PROJECT_SOURCE_DIR}/include)

add_subdirectory(src)
add_subdirectory(test)
add_subdirectory(app)
