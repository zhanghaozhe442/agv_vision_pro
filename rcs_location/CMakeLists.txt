cmake_minimum_required(VERSION 3.16)
project(rcs_location LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)

add_executable(rcs_location_node src/rcs_location_node.cpp src/field_pose_decoder.cpp)
target_include_directories(rcs_location_node PRIVATE include)
ament_target_dependencies(rcs_location_node geometry_msgs rclcpp)

install(TARGETS rcs_location_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  enable_testing()
  add_executable(rcs_location_decoder_test test/test_field_pose.cpp src/field_pose_decoder.cpp)
  target_include_directories(rcs_location_decoder_test PRIVATE include)
  add_test(NAME field_pose_decoder COMMAND rcs_location_decoder_test)
endif()

ament_package()
