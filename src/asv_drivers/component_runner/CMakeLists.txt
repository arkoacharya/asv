cmake_minimum_required(VERSION 3.16)
project(component_runner LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(class_loader REQUIRED)
find_package(ament_index_cpp REQUIRED)

add_executable(component_runner src/component_runner.cpp)
ament_target_dependencies(component_runner rclcpp rclcpp_components class_loader ament_index_cpp)
install(TARGETS component_runner DESTINATION lib/${PROJECT_NAME})

ament_package()
