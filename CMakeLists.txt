cmake_minimum_required(VERSION 3.8)
project(depthImage2Pointcloud_pkg)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(message_filters REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED)
find_package(image_transport REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(PCL REQUIRED)
# include_directories(
#   include
#   ${rclcpp_INCLUDE_DIRS}
#   ${std_msgs_INCLUDE_DIRS}
#   ${sensor_msgs_INCLUDE_DIRS}
#   ${message_filters_INCLUDE_DIRS}
#   ${EIGEN3_INCLUDE_DIRS}
#   ${cv_bridge_INCLUDE_DIRS}
#   ${OpenCV_INCLUDE_DIRS}
# )

include_directories(
  ${EIGEN3_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
)

add_executable(depthImage2Pointcloud
  src/main.cpp
)

ament_target_dependencies(depthImage2Pointcloud
  rclcpp
  std_msgs
  sensor_msgs
  message_filters
  cv_bridge
  OpenCV
  image_transport
  pcl_conversions
)

install(TARGETS depthImage2Pointcloud
  DESTINATION lib/${PROJECT_NAME}
)


target_link_libraries(depthImage2Pointcloud
  ${PCL_LIBRARIES}
)

if(BUILD_TESTING)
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
