cmake -S . -B build -G "MinGW Makefiles" "-DCMAKE_C_COMPILER=D:/MinGW_W64/ucrt64/bin/gcc.exe" "-DCMAKE_CXX_COMPILER=D:/MinGW_W64/ucrt64/bin/g++.exe"

.\bin\run_kitti_stereo.exe --config_file=./config/default.yaml

模块	所在线程	工作触发方式
Frontend	主线程	调用 AddFrame()
Backend	独立线程	接收到条件变量的通知
Viewer	独立线程	不断循环，主动读取数据

主线程每读取一帧，就主动调用一次前端。

$env:Path = "D:\MinGW_W64\ucrt64\bin;D:\DYX_PyProject\C++_study\g2o-install\bin;D:\DYX_PyProject\C++_study\Pangolin-install\bin;D:\OpenCv\install-mingw\bin;D:\Realsense_D405\RealSense SDK 2.0\bin\x64;$PWD\lib;" + $env:Path

.\bin\run_kitti_stereo.exe --config_file=./config/default.yaml

cmake --build build -j8

.\bin\run_kitti_stereo.exe --config_file=./config/default.yaml 2>&1 | Tee-Object -FilePath ./results/run_log.txt | Select-String '\[Loop|\[PGO|Tracking lost'