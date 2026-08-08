cmake_minimum_required(VERSION 3.16)
project(multi_mapcher VERSION 0.1.0 LANGUAGES CXX)

include(GNUInstallDirs)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(MULTI_MAPCHER_BUILD_TESTS "Build C++ tests" ON)
option(MULTI_MAPCHER_BUILD_KISS_MATCHER "Build the bundled KISS-Matcher" ON)

if("$ENV{ROS_VERSION}" STREQUAL "1")
  set(MULTI_MAPCHER_ROS1_DEFAULT ON)
else()
  set(MULTI_MAPCHER_ROS1_DEFAULT OFF)
endif()
if("$ENV{ROS_VERSION}" STREQUAL "2")
  set(MULTI_MAPCHER_ROS2_DEFAULT ON)
else()
  set(MULTI_MAPCHER_ROS2_DEFAULT OFF)
endif()
option(MULTI_MAPCHER_BUILD_ROS1 "Build the ROS 1 interface" ${MULTI_MAPCHER_ROS1_DEFAULT})
option(MULTI_MAPCHER_BUILD_ROS2 "Build the ROS 2 interface" ${MULTI_MAPCHER_ROS2_DEFAULT})

if(MULTI_MAPCHER_BUILD_ROS1 AND MULTI_MAPCHER_BUILD_ROS2)
  message(FATAL_ERROR "ROS 1 and ROS 2 interfaces must be built in separate build trees")
endif()

if(MULTI_MAPCHER_BUILD_ROS1)
  find_package(catkin REQUIRED COMPONENTS geometry_msgs nav_msgs pcl_conversions roscpp sensor_msgs)
  catkin_package(
    INCLUDE_DIRS cpp/include ros1/include
    LIBRARIES multi_mapcher_core
    CATKIN_DEPENDS geometry_msgs nav_msgs pcl_conversions roscpp sensor_msgs
  )
endif()

if(MULTI_MAPCHER_BUILD_ROS2)
  find_package(ament_cmake REQUIRED)
endif()

if(MULTI_MAPCHER_BUILD_TESTS)
  enable_testing()
endif()

add_subdirectory(cpp)

if(MULTI_MAPCHER_BUILD_ROS1)
  add_subdirectory(ros1)
endif()

if(MULTI_MAPCHER_BUILD_ROS2)
  add_subdirectory(ros2)
endif()

install(
  DIRECTORY config
  DESTINATION ${CMAKE_INSTALL_DATADIR}/${PROJECT_NAME}
  PATTERN "*.local.yaml" EXCLUDE
)

install(
  FILES README.md LICENSE CITATION.cff THIRD_PARTY_NOTICES.md
  DESTINATION ${CMAKE_INSTALL_DATADIR}/${PROJECT_NAME}
)

install(
  DIRECTORY docs
  DESTINATION ${CMAKE_INSTALL_DATADIR}/${PROJECT_NAME}
)

if(MULTI_MAPCHER_BUILD_ROS2)
  ament_export_include_directories(include)
  ament_export_libraries(multi_mapcher_core)
  ament_export_dependencies(
    Eigen3
    GTSAM
    PCL
    geometry_msgs
    nav_msgs
    pcl_conversions
    rclcpp
    sensor_msgs
    yaml-cpp
  )
  ament_package()
endif()
