cmake_minimum_required(VERSION 3.0.2)
project(reverse_assist)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  sensor_msgs
  pcl_ros
)

find_package(PCL REQUIRED)
include_directories(${PCL_INCLUDE_DIRS})
link_directories(${PCL_LIBRARY_DIRS})
add_definitions(${PCL_DEFINITIONS})

find_package(rs_driver REQUIRED)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${rs_driver_INCLUDE_DIRS}
)

catkin_package()
add_executable(pointcloud_publisher_node
  src/pointcloud_publisher.cpp
)

target_link_libraries(pointcloud_publisher_node ${rs_driver_LIBRARIES}  ${catkin_LIBRARIES}  ${PCL_LIBRARIES} pthread )

add_dependencies(pointcloud_publisher_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})