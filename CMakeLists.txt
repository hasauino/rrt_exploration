cmake_minimum_required(VERSION 3.20)
project(rrt_exploration)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(visualization_msgs REQUIRED)

# The algorithms. They only use ROS for the type of the map.
add_library(${PROJECT_NAME}_core STATIC
  src/assignment.cpp
  src/grid.cpp
  src/information_gain.cpp
  src/opencv_frontiers.cpp
  src/point_index.cpp
  src/route_assignment.cpp
  src/routes.cpp
  src/rrt.cpp
  src/travel.cpp
)
target_compile_features(${PROJECT_NAME}_core PUBLIC cxx_std_20)
set_target_properties(${PROJECT_NAME}_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(${PROJECT_NAME}_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_link_libraries(${PROJECT_NAME}_core
  PUBLIC ${nav_msgs_TARGETS}
  PRIVATE opencv_core opencv_imgproc tf2::tf2 tf2_geometry_msgs::tf2_geometry_msgs
)

# The nodes
add_library(${PROJECT_NAME}_components SHARED
  src/assigner.cpp
  src/filter.cpp
  src/frames.cpp
  src/global_rrt_detector.cpp
  src/local_rrt_detector.cpp
  src/map.cpp
  src/navigator.cpp
  src/opencv_detector.cpp
  src/robot.cpp
  src/rrt_detector.cpp
)
target_link_libraries(${PROJECT_NAME}_components PRIVATE
  ${PROJECT_NAME}_core
  ${geometry_msgs_TARGETS}
  ${nav2_msgs_TARGETS}
  ${std_msgs_TARGETS}
  ${std_srvs_TARGETS}
  ${tf2_msgs_TARGETS}
  ${visualization_msgs_TARGETS}
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
  rclcpp_components::component
  tf2::tf2
  tf2_geometry_msgs::tf2_geometry_msgs
  tf2_ros::tf2_ros
)
rclcpp_components_register_node(${PROJECT_NAME}_components
  PLUGIN rrt_exploration::GlobalRrtDetector EXECUTABLE global_rrt_detector)
rclcpp_components_register_node(${PROJECT_NAME}_components
  PLUGIN rrt_exploration::LocalRrtDetector EXECUTABLE local_rrt_detector)
rclcpp_components_register_node(${PROJECT_NAME}_components
  PLUGIN rrt_exploration::OpencvDetector EXECUTABLE opencv_detector)
rclcpp_components_register_node(${PROJECT_NAME}_components
  PLUGIN rrt_exploration::Filter EXECUTABLE filter)
rclcpp_components_register_node(${PROJECT_NAME}_components
  PLUGIN rrt_exploration::Assigner EXECUTABLE assigner)

install(TARGETS ${PROJECT_NAME}_components
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # The source files have no copyright headers: see LICENSE.md
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_core
    test/test_assignment.cpp
    test/test_blacklist.cpp
    test/test_frontiers.cpp
    test/test_grid.cpp
    test/test_information_gain.cpp
    test/test_route_assignment.cpp
    test/test_routes.cpp
    test/test_rrt.cpp
    test/test_travel.cpp
  )
  target_link_libraries(test_core ${PROJECT_NAME}_core)

  # The tests that use ROS run in their own domains, so that they do not see each other or robots on
  # the network.
  ament_add_gtest(test_navigator test/test_navigator.cpp
    ENV ROS_DOMAIN_ID=90 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST)
  target_link_libraries(test_navigator
    ${PROJECT_NAME}_components
    ${PROJECT_NAME}_core
    ${geometry_msgs_TARGETS}
    ${nav2_msgs_TARGETS}
    ${tf2_msgs_TARGETS}
    rclcpp::rclcpp
    rclcpp_action::rclcpp_action
    tf2_ros::tf2_ros
  )

  find_package(launch_testing_ament_cmake REQUIRED)
  set(domain 91)
  foreach(strategy market route)
    foreach(robots single multi)
      add_launch_test(test/test_${robots}_robot.py
        TARGET test_${robots}_robot_${strategy} TIMEOUT 90
        ENV ROS_DOMAIN_ID=${domain} ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST STRATEGY=${strategy})
      math(EXPR domain "${domain} + 1")
    endforeach()
  endforeach()
endif()

ament_package()
