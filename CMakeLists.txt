cmake_minimum_required(VERSION 3.8)
project(to_smart_uha_converter)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_gtest REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(pure_ros2_msgs REQUIRED)

include_directories(include)

# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

add_library(ackermann_utils
  src/utils/ackermann_utils.cpp
)

# Input listener base class library (header-only interface)
add_library(input_listener
  src/listeners/joy_listener.cpp
  src/listeners/twist_listener.cpp
  src/listeners/laser_listener.cpp
)

add_executable(to_smart_uha_converter 
  src/to_smart_uha_converter.cpp
  src/utils/converter_utils.cpp
  src/handlers/subscribers_handler.cpp
  src/handlers/publishers_handler.cpp
  src/handlers/parameters_handler.cpp
  src/handlers/timers_handler.cpp
)

# Set include directories for libraries
target_include_directories(ackermann_utils PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_include_directories(input_listener PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

# Set dependencies for libraries
ament_target_dependencies(ackermann_utils
)

# Input listener needs all message types used by its children
ament_target_dependencies(input_listener
  rclcpp
  sensor_msgs
  geometry_msgs
)

# Set dependencies for main executable
ament_target_dependencies(
  to_smart_uha_converter
  rclcpp
  sensor_msgs
  geometry_msgs
  pure_ros2_msgs
)

target_include_directories(to_smart_uha_converter PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

# Link libraries to executable
target_link_libraries(to_smart_uha_converter
  ackermann_utils
  input_listener
)

target_compile_features(to_smart_uha_converter PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17

install(TARGETS 
  to_smart_uha_converter
  input_listener
  ackermann_utils
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY
  launch
  config
  test
  DESTINATION share/${PROJECT_NAME}/
)

install(
  DIRECTORY include/
  DESTINATION include
)

ament_export_include_directories(include)


if(BUILD_TESTING)
  # find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  # set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  # set(ament_cmake_cpplint_FOUND TRUE)
  # ament_lint_auto_find_test_dependencies()
endif()

if(BUILD_TESTING)
  ament_add_gtest(test_ackermann test/test_ackermann.cpp)
  if(TARGET test_ackermann)
    target_link_libraries(test_ackermann ackermann_utils)
  endif()
endif()

ament_package()
