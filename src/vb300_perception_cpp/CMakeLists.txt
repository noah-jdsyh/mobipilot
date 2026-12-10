cmake_minimum_required(VERSION 3.14)
project(vb300_perception_cpp)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(PCL REQUIRED)

add_executable(perception_merge_node src/perception_merge_node.cpp)
target_include_directories(perception_merge_node SYSTEM PRIVATE ${PCL_INCLUDE_DIRS})
target_link_libraries(perception_merge_node ${PCL_LIBRARIES})
ament_target_dependencies(perception_merge_node rclcpp sensor_msgs pcl_conversions)

install(TARGETS perception_merge_node DESTINATION lib/${PROJECT_NAME})

ament_package()
