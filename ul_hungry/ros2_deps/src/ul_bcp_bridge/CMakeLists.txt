cmake_minimum_required(VERSION 3.16)

project(ul_bcp_bridge LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(UL_BCP_BUILD_ROS2 "Build the ROS2 bridge node" ON)
option(UL_BCP_BUILD_TESTS "Build environment-independent codec tests" ON)

add_library(ul_bcp_codec STATIC
  src/bcp_codec.cpp
  src/chassis_control_mux.cpp
  src/chassis_data_adapter.cpp
  src/fire_gate.cpp
  src/gimbal_angle_adapter.cpp
  src/realtime_command_slots.cpp
)
target_include_directories(ul_bcp_codec PUBLIC include)

if(UL_BCP_BUILD_ROS2)
  find_package(ament_cmake REQUIRED)
  find_package(diagnostic_msgs REQUIRED)
  find_package(geometry_msgs REQUIRED)
  find_package(nav_msgs REQUIRED)
  find_package(rclcpp REQUIRED)
  find_package(sensor_msgs REQUIRED)
  find_package(tf2_ros REQUIRED)
  find_package(ul_bcp_msgs REQUIRED)

  add_executable(ul_bcp_bridge_node
    src/bcp_bridge_node.cpp
    src/serial_port.cpp
  )
  # NOTE: ament_target_dependencies() 内部使用无关键字的 target_link_libraries，
  # 因此这里也必须使用无关键字写法，否则 CMake 会报 "all-keyword or all-plain" 错误。
  target_link_libraries(ul_bcp_bridge_node ul_bcp_codec)
  ament_target_dependencies(ul_bcp_bridge_node
    diagnostic_msgs
    geometry_msgs
    nav_msgs
    rclcpp
    sensor_msgs
    tf2_ros
    ul_bcp_msgs
  )

  install(TARGETS ul_bcp_codec ul_bcp_bridge_node
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION lib/${PROJECT_NAME}
  )
  install(DIRECTORY include/ DESTINATION include)
  install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
  install(PROGRAMS
    scripts/virtual_h723.py
    scripts/verify_ul_link.py
    scripts/verify_ul_link.sh
    DESTINATION lib/${PROJECT_NAME}
  )
endif()

if(UL_BCP_BUILD_TESTS)
  enable_testing()
  add_executable(ul_bcp_codec_tests test/bcp_codec_tests.cpp)
  target_link_libraries(ul_bcp_codec_tests PRIVATE ul_bcp_codec)
  add_test(NAME ul_bcp_codec_tests COMMAND ul_bcp_codec_tests)

  add_executable(fire_gate_tests test/fire_gate_tests.cpp)
  target_link_libraries(fire_gate_tests PRIVATE ul_bcp_codec)
  add_test(NAME fire_gate_tests COMMAND fire_gate_tests)

  add_executable(gimbal_angle_adapter_tests test/gimbal_angle_adapter_tests.cpp)
  target_link_libraries(gimbal_angle_adapter_tests PRIVATE ul_bcp_codec)
  add_test(NAME gimbal_angle_adapter_tests COMMAND gimbal_angle_adapter_tests)

  add_executable(chassis_stage2_tests test/chassis_stage2_tests.cpp)
  target_link_libraries(chassis_stage2_tests PRIVATE ul_bcp_codec)
  add_test(NAME chassis_stage2_tests COMMAND chassis_stage2_tests)

  add_executable(legacy_codec_tests test/legacy_codec_tests.cpp)
  target_link_libraries(legacy_codec_tests PRIVATE ul_bcp_codec)
  add_test(NAME legacy_codec_tests COMMAND legacy_codec_tests)

  find_package(Python3 COMPONENTS Interpreter QUIET)
  if(Python3_Interpreter_FOUND)
    add_test(
      NAME virtual_h723_tests
      COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/test/test_virtual_h723.py
    )
  endif()
endif()

if(UL_BCP_BUILD_ROS2)
  ament_export_include_directories(include)
  ament_export_libraries(ul_bcp_codec)
  ament_package()
endif()

