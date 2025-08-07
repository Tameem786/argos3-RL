cmake_minimum_required(VERSION 3.5)
project(argos3_rl)

find_package(ARGoS REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

include_directories(${ARGOS_INCLUDE_DIRS} ${rclcpp_INCLUDE_DIRS} ${geometry_msgs_INCLUDE_DIRS} ${sensor_msgs_INCLUDE_DIRS})
link_directories(${ARGOS_LIBRARY_DIRS})

add_library(simple_rl_controller SHARED
    simple_rl_controller.cpp
    nav_rl_controller.cpp
    nav_loop_functions.h
)
target_link_libraries(simple_rl_controller ${ARGOS_LIBRARIES} ${rclcpp_LIBRARIES} ${geometry_msgs_LIBRARIES} ${sensor_msgs_LIBRARIES})

ament_target_dependencies(simple_rl_controller rclcpp geometry_msgs sensor_msgs)
ament_package()