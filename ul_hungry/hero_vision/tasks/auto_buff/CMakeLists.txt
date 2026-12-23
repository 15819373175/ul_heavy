cmake_minimum_required(VERSION 3.16)
find_package(OpenVINO REQUIRED)
find_package(Ceres QUIET)  # 源码零使用，改为可选，避免环境问题阻塞整个工程

add_library(auto_buff OBJECT 
    buff_type.cpp
    buff_detector.cpp
    buff_solver.cpp
    buff_aimer.cpp
    buff_target.cpp
    yolo11_buff.cpp
)

target_link_libraries(auto_buff auto_aim openvino::runtime ${CERES_LIBRARIES})
