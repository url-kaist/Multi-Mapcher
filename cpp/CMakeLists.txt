find_package(Eigen3 REQUIRED)
find_package(GTSAM REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io registration)
find_package(yaml-cpp REQUIRED)

if(MULTI_MAPCHER_BUILD_KISS_MATCHER)
  set(BUILD_TESTING OFF CACHE BOOL "Disable third-party tests" FORCE)
  set(BUILD_TESTS OFF CACHE BOOL "Disable ROBIN tests" FORCE)
  set(USE_SYSTEM_EIGEN3 ON CACHE BOOL "" FORCE)
  set(USE_SYSTEM_TBB ON CACHE BOOL "" FORCE)
  set(USE_SYSTEM_ROBIN OFF CACHE BOOL "" FORCE)
  set(CMAKE_POSITION_INDEPENDENT_CODE ON)
  add_subdirectory(
    ${PROJECT_SOURCE_DIR}/third_party/kiss_matcher/cpp/kiss_matcher
    ${PROJECT_BINARY_DIR}/third_party/kiss_matcher
    EXCLUDE_FROM_ALL
  )
else()
  find_package(kiss_matcher REQUIRED CONFIG)
endif()

add_library(multi_mapcher_core
  src/configuration.cpp
  src/converted_dataset.cpp
  src/isae_evaluator.cpp
  src/multi_session_pgo.cpp
  src/pgo_utils.cpp
  src/registration.cpp
  src/result_io.cpp
  src/session_io.cpp
  src/single_session_pgo.cpp
)
add_library(multi_mapcher::core ALIAS multi_mapcher_core)

target_include_directories(multi_mapcher_core
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

target_link_libraries(multi_mapcher_core
  PUBLIC
    Eigen3::Eigen
    gtsam
    ${PCL_LIBRARIES}
    kiss_matcher::kiss_matcher_core
    yaml-cpp
)

target_compile_options(multi_mapcher_core PRIVATE -Wall -Wextra -Wpedantic)

install(
  TARGETS multi_mapcher_core
  ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
  LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
  RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
)

install(
  DIRECTORY include/multi_mapcher
  DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}
)

if(MULTI_MAPCHER_BUILD_TESTS)
  add_executable(session_io_test tests/session_io_test.cpp)
  target_link_libraries(session_io_test PRIVATE multi_mapcher::core)
  target_compile_definitions(
    session_io_test PRIVATE MULTI_MAPCHER_SOURCE_DIR="${PROJECT_SOURCE_DIR}"
  )
  add_test(NAME session_io_test COMMAND session_io_test)

  add_executable(pipeline_handoff_test tests/pipeline_handoff_test.cpp)
  target_link_libraries(pipeline_handoff_test PRIVATE multi_mapcher::core)
  target_compile_definitions(
    pipeline_handoff_test PRIVATE MULTI_MAPCHER_SOURCE_DIR="${PROJECT_SOURCE_DIR}"
  )
  add_test(NAME pipeline_handoff_test COMMAND pipeline_handoff_test)
endif()
