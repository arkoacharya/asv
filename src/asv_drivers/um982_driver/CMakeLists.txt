cmake_minimum_required(VERSION 3.16)
project(um982_driver LANGUAGES CXX)

# Builds two ways:
#   * inside a ROS 2 workspace (colcon): core library, ROS component, probe, tests;
#   * plain CMake without ROS:            core library, probe, tests (bench machines, CI).
# Layout (docs/conventions.md): include/um982_driver/ + src/core/ (ROS-free) + src/ros/ + test/.

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(Threads REQUIRED)
find_package(ament_cmake QUIET)

add_library(um982_core STATIC
  src/core/protocol.cpp
  src/core/framer.cpp
  src/core/decoder.cpp
  src/core/epoch_clock.cpp
  src/core/processor.cpp
  src/core/serial_port.cpp
  src/core/device.cpp
  src/core/chrony_shm.cpp
)
set_target_properties(um982_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(um982_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(um982_core PUBLIC Threads::Threads)

add_executable(um982_probe tools/um982_probe.cpp)
target_link_libraries(um982_probe um982_core)

set(UM982_TESTS
  test/test_protocol.cpp
  test/test_framer.cpp
  test/test_decoder.cpp
  test/test_epoch_clock.cpp
  test/test_processor.cpp
  test/test_device_config.cpp
  test/test_chrony_shm.cpp
)

if(ament_cmake_FOUND)
  find_package(rclcpp REQUIRED)
  find_package(rclcpp_components REQUIRED)
  find_package(sensor_msgs REQUIRED)
  find_package(geometry_msgs REQUIRED)
  find_package(diagnostic_msgs REQUIRED)
  find_package(diagnostic_updater REQUIRED)
  find_package(asv_interfaces REQUIRED)

  add_library(um982_component SHARED src/ros/um982_node.cpp)
  target_link_libraries(um982_component um982_core)
  ament_target_dependencies(um982_component
    rclcpp rclcpp_components sensor_msgs geometry_msgs diagnostic_msgs diagnostic_updater
    asv_interfaces)
  rclcpp_components_register_node(um982_component
    PLUGIN "asv::Um982Driver"
    EXECUTABLE um982_node)

  install(TARGETS um982_component
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION bin)
  install(TARGETS um982_probe RUNTIME DESTINATION lib/${PROJECT_NAME})
  install(PROGRAMS tools/um982_sim.py tools/um982_bag_report.py DESTINATION lib/${PROJECT_NAME})
  install(DIRECTORY include/ DESTINATION include)

  if(BUILD_TESTING)
    find_package(ament_cmake_gtest REQUIRED)
    ament_add_gtest(test_um982_core ${UM982_TESTS})
    target_include_directories(test_um982_core PRIVATE test)
    target_link_libraries(test_um982_core um982_core)
  endif()

  ament_package()
else()
  message(STATUS "ament_cmake not found: building the ROS-independent core, probe and tests only")
  enable_testing()
  find_package(GTest REQUIRED)
  add_executable(test_um982_core ${UM982_TESTS})
  target_include_directories(test_um982_core PRIVATE test)
  target_link_libraries(test_um982_core um982_core GTest::gtest_main)
  include(GoogleTest)
  gtest_discover_tests(test_um982_core)
endif()
