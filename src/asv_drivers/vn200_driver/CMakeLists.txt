cmake_minimum_required(VERSION 3.16)
project(vn200_driver LANGUAGES CXX)

# Builds two ways:
#   * inside a ROS 2 workspace (colcon): core library, ROS component, probe, tests;
#   * plain CMake without ROS:            core library, probe, tests (for bench/CI use).

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(Eigen3 REQUIRED)
find_package(Threads REQUIRED)
find_package(ament_cmake QUIET)

add_library(vn200_core STATIC
  src/protocol.cpp
  src/framer.cpp
  src/decoder.cpp
  src/clock_sync.cpp
  src/frames.cpp
  src/serial_port.cpp
  src/device.cpp
  src/processor.cpp
)
set_target_properties(vn200_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(vn200_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(vn200_core PUBLIC Eigen3::Eigen Threads::Threads)

add_executable(vn200_probe tools/vn200_probe.cpp)
target_link_libraries(vn200_probe vn200_core)

set(VN200_TESTS
  test/test_protocol.cpp
  test/test_framer.cpp
  test/test_decoder.cpp
  test/test_clock_sync.cpp
  test/test_frames.cpp
  test/test_processor.cpp
  test/test_serial_port.cpp
)

if(ament_cmake_FOUND)
  find_package(rclcpp REQUIRED)
  find_package(rclcpp_components REQUIRED)
  find_package(sensor_msgs REQUIRED)
  find_package(geometry_msgs REQUIRED)
  find_package(diagnostic_msgs REQUIRED)
  find_package(diagnostic_updater REQUIRED)
  find_package(asv_interfaces REQUIRED)

  add_library(vn200_component SHARED src/vn200_node.cpp)
  target_link_libraries(vn200_component vn200_core)
  ament_target_dependencies(vn200_component
    rclcpp rclcpp_components sensor_msgs geometry_msgs diagnostic_msgs diagnostic_updater
    asv_interfaces)
  rclcpp_components_register_node(vn200_component
    PLUGIN "asv::Vn200Driver"
    EXECUTABLE vn200_node)

  install(TARGETS vn200_component
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION bin)
  install(TARGETS vn200_probe RUNTIME DESTINATION lib/${PROJECT_NAME})
  install(PROGRAMS tools/vn200_sim.py DESTINATION lib/${PROJECT_NAME})
  install(DIRECTORY include/ DESTINATION include)

  if(BUILD_TESTING)
    find_package(ament_cmake_gtest REQUIRED)
    ament_add_gtest(test_vn200_core ${VN200_TESTS})
    target_include_directories(test_vn200_core PRIVATE test)
    target_link_libraries(test_vn200_core vn200_core)
  endif()

  ament_package()
else()
  message(STATUS "ament_cmake not found: building the ROS-independent core, probe and tests only")
  enable_testing()
  find_package(GTest REQUIRED)
  add_executable(test_vn200_core ${VN200_TESTS})
  target_include_directories(test_vn200_core PRIVATE test)
  target_link_libraries(test_vn200_core vn200_core GTest::gtest_main)
  include(GoogleTest)
  gtest_discover_tests(test_vn200_core)
endif()
