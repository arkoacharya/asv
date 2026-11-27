cmake_minimum_required(VERSION 3.16)
project(attitude_tf LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

add_library(attitude_tf_component SHARED src/attitude_tf_node.cpp)
target_include_directories(attitude_tf_component PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(attitude_tf_component Eigen3::Eigen)
ament_target_dependencies(attitude_tf_component
  rclcpp rclcpp_components sensor_msgs geometry_msgs tf2 tf2_ros)
rclcpp_components_register_node(attitude_tf_component
  PLUGIN "asv::AttitudeTf"
  EXECUTABLE attitude_tf_node)

install(TARGETS attitude_tf_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_attitude_math test/test_attitude_math.cpp)
  target_include_directories(test_attitude_math PRIVATE include)
  target_link_libraries(test_attitude_math Eigen3::Eigen)
endif()

ament_package()
