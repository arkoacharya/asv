cmake_minimum_required(VERSION 3.16)
project(safety_mcu_bridge)

find_package(ament_cmake REQUIRED)

# Skeleton (phase 1 (link), 2 (used by supervisor)): no targets yet. Planned nodes and interfaces: README.md.
# Layout when code lands (docs/conventions.md): include/safety_mcu_bridge/ + src/core/ (ROS-free
# library, gtest) + src/ros/ (thin components) + test/.

ament_package()
