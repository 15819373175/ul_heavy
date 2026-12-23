cmake_minimum_required(VERSION 3.16)

# 查找依赖
find_package(OpenCV REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(Threads REQUIRED)

# 串口库
add_subdirectory(serial)

# 创建 io 静态库
add_library(io STATIC
    hikrobot/hikrobot.cpp
    mindvision/mindvision.cpp
    usbcamera/usbcamera.cpp
    camera.cpp
    cboard.cpp
    dm_imu/dm_imu.cpp
    gimbal/gimbal.cpp
)

# io 模块需要的头文件路径
target_include_directories(io PUBLIC
    # 项目根目录
    ${PROJECT_SOURCE_DIR}

    # OpenCV，例如 /usr/include/opencv4
    ${OpenCV_INCLUDE_DIRS}

    # 海康相机 SDK
    ${CMAKE_CURRENT_SOURCE_DIR}/hikrobot/include

    # 迈德威视相机 SDK
    ${CMAKE_CURRENT_SOURCE_DIR}/mindvision/include
)

################## 海康相机 SDK ##################

if(CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64|AMD64")
    target_link_directories(io PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/hikrobot/lib/amd64
    )
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm64")
    target_link_directories(io PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/hikrobot/lib/arm64
    )
else()
    message(
        FATAL_ERROR
        "Unsupported architecture: ${CMAKE_SYSTEM_PROCESSOR}"
    )
endif()

################## 迈德威视相机 SDK ##################

if(CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64|AMD64")
    target_link_directories(io PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/mindvision/lib/amd64
    )
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm64")
    target_link_directories(io PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/mindvision/lib/arm64
    )
else()
    message(
        FATAL_ERROR
        "Unsupported architecture: ${CMAKE_SYSTEM_PROCESSOR}"
    )
endif()

################## 链接依赖库 ##################

target_link_libraries(io PUBLIC
    MvCameraControl
    MVSDK
    usb-1.0
    yaml-cpp
    serial
    Threads::Threads
    ${OpenCV_LIBS}
)

################## 检查 ROS2 环境 ##################

find_package(ament_cmake QUIET)
find_package(rclcpp QUIET)
find_package(std_msgs QUIET)
find_package(rosidl_typesupport_cpp QUIET)
find_package(sp_msgs QUIET)
find_package(ul_bcp_msgs QUIET)
find_package(ul_bcp_bridge QUIET)

# UL unified bridge client has no serial ownership and is compiled only when its
# ROS2 interface package has already been built and sourced.
if(
    ament_cmake_FOUND
    AND rclcpp_FOUND
    AND ul_bcp_msgs_FOUND
    AND ul_bcp_bridge_FOUND
)
    target_sources(io PRIVATE
        gimbal/gimbal_bridge_client.cpp
    )

    # 注意：io 已在上面使用关键字签名 target_link_libraries(io PUBLIC ...)，
    # 而 ament_target_dependencies() 内部使用普通签名；同一个 target 混用两种
    # 签名会直接触发 CMake 错误，因此这里显式展开 UL bridge 依赖。
    target_link_libraries(io PUBLIC
        ${rclcpp_LIBRARIES}
        ${ul_bcp_msgs_TARGETS}
        ${ul_bcp_bridge_LIBRARIES}
    )
    target_include_directories(io PUBLIC
        ${rclcpp_INCLUDE_DIRS}
        ${ul_bcp_msgs_INCLUDE_DIRS}
        ${ul_bcp_bridge_INCLUDE_DIRS}
    )
else()
    message(
        STATUS
        "ul_bcp_msgs/ul_bcp_bridge/rclcpp not found, skipping GimbalBridgeClient."
    )
endif()

# ROS2 依赖完整时才编译 ROS2 代码
if(
    NOT ament_cmake_FOUND
    OR NOT rclcpp_FOUND
    OR NOT std_msgs_FOUND
    OR NOT rosidl_typesupport_cpp_FOUND
    OR NOT sp_msgs_FOUND
)
    message(
        WARNING
        "ROS2 not found, skipping ROS2 specific code."
    )
else()
    message(
        STATUS
        "ROS2 environment found, compiling ROS2-related code."
    )

    target_sources(io PRIVATE
        ros2/publish2nav.cpp
        ros2/ros2.cpp
        ros2/subscribe2nav.cpp
    )

    # 同上：保持关键字签名，避免与 ament_target_dependencies() 混用。
    target_link_libraries(io PUBLIC
        ${rclcpp_LIBRARIES}
        ${std_msgs_TARGETS}
        ${sp_msgs_TARGETS}
    )
    target_include_directories(io PUBLIC
        ${rclcpp_INCLUDE_DIRS}
        ${std_msgs_INCLUDE_DIRS}
        ${sp_msgs_INCLUDE_DIRS}
    )
endif()
