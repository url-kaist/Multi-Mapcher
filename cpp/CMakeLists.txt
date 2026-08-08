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

set(MULTI_MAPCHER_CLI_TARGETS
  multi_mapcher_align_maps
  multi_mapcher_evaluate_isae
  multi_mapcher_prepare_session
  multi_mapcher_single_session
  multi_mapcher_multi_session
)

add_executable(multi_mapcher_prepare_session apps/prepare_session.cpp)
target_link_libraries(multi_mapcher_prepare_session PRIVATE multi_mapcher::core)

add_executable(multi_mapcher_single_session apps/single_session_pgo.cpp)
target_link_libraries(multi_mapcher_single_session PRIVATE multi_mapcher::core)

add_executable(multi_mapcher_multi_session apps/multi_session_pgo.cpp)
target_link_libraries(multi_mapcher_multi_session PRIVATE multi_mapcher::core)

add_executable(multi_mapcher_evaluate_isae apps/evaluate_isae.cpp)
target_link_libraries(multi_mapcher_evaluate_isae PRIVATE multi_mapcher::core)

add_executable(multi_mapcher_align_maps apps/align_maps.cpp)
target_link_libraries(multi_mapcher_align_maps PRIVATE multi_mapcher::core)

set_target_properties(
  ${MULTI_MAPCHER_CLI_TARGETS}
  PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${PROJECT_BINARY_DIR}/bin"
)

install(
  TARGETS ${MULTI_MAPCHER_CLI_TARGETS}
  RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
)

if(MULTI_MAPCHER_BUILD_TESTS)
  add_executable(session_io_test tests/session_io_test.cpp)
  target_link_libraries(session_io_test PRIVATE multi_mapcher::core)
  target_compile_definitions(
    session_io_test PRIVATE MULTI_MAPCHER_SOURCE_DIR="${PROJECT_SOURCE_DIR}"
  )
  add_test(NAME session_io_test COMMAND session_io_test)
endif()
