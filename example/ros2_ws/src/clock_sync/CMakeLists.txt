cmake_minimum_required(VERSION 3.8)
project(clock_sync)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(Threads REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

# Library
add_library(${PROJECT_NAME}
  src/host/clock_sync_algorithm.cpp
  src/host/host_synchronizer.cpp
  src/remote/remote_responder.cpp
)

# Require C++20
target_compile_features(${PROJECT_NAME} PUBLIC c_std_17 cxx_std_20)  # Require C17 and C++20

target_link_libraries(${PROJECT_NAME} PUBLIC Threads::Threads)

# Header path
target_include_directories(${PROJECT_NAME}
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

# Install
install(
  DIRECTORY include/
  DESTINATION include
)

install(
  TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

# Export
ament_export_targets(
  export_${PROJECT_NAME}
  HAS_LIBRARY_TARGET
)

ament_export_include_directories(include)
ament_export_dependencies(Threads)

if(BUILD_TESTING)
  enable_testing()
  add_executable(test_host_synchronizer test/test_host_synchronizer.cpp)
  target_link_libraries(test_host_synchronizer PRIVATE ${PROJECT_NAME})
  add_test(NAME test_host_synchronizer COMMAND test_host_synchronizer)

  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
