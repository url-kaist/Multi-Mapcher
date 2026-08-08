add_executable(multi_mapcher_ros1_node src/multi_mapcher_node.cpp)

target_include_directories(multi_mapcher_ros1_node
  PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${catkin_INCLUDE_DIRS}
)

target_link_libraries(multi_mapcher_ros1_node
  PRIVATE
    multi_mapcher::core
    ${catkin_LIBRARIES}
)

target_compile_options(multi_mapcher_ros1_node PRIVATE -Wall -Wextra -Wpedantic)

install(
  TARGETS multi_mapcher_ros1_node
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(
  DIRECTORY launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
