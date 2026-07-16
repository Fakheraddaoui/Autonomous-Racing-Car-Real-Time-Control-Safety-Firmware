cmake_minimum_required(VERSION 3.8)
project(racing_path_planner)

set(CMAKE_CXX_STANDARD 17)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

add_library(pure_pursuit src/pure_pursuit.cpp)
target_include_directories(pure_pursuit PUBLIC include)

add_executable(planner_node src/planner_node.cpp)
target_link_libraries(planner_node pure_pursuit)
ament_target_dependencies(planner_node rclcpp geometry_msgs nav_msgs sensor_msgs)

install(TARGETS planner_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_pure_pursuit test/test_pure_pursuit.cpp)
  target_link_libraries(test_pure_pursuit pure_pursuit)
endif()

ament_package()
