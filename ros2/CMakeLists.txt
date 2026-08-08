find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)

add_executable(multi_mapcher_ros2_node src/multi_mapcher_node.cpp)

target_include_directories(multi_mapcher_ros2_node
  PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_link_libraries(multi_mapcher_ros2_node multi_mapcher::core)

ament_target_dependencies(
  multi_mapcher_ros2_node
  geometry_msgs
  nav_msgs
  pcl_conversions
  rclcpp
  sensor_msgs
)

target_compile_options(multi_mapcher_ros2_node PRIVATE -Wall -Wextra -Wpedantic)

install(
  TARGETS multi_mapcher_ros2_node
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)
