cmake_minimum_required(VERSION 3.8)
project(ethercat_bridge)
set(CMAKE_CXX_STANDARD 17)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)

add_library(pdo_codec src/pdo_codec.cpp)
target_include_directories(pdo_codec PUBLIC include)

add_executable(bridge_node src/bridge_node.cpp)
target_link_libraries(bridge_node pdo_codec)
ament_target_dependencies(bridge_node rclcpp geometry_msgs nav_msgs)

install(TARGETS bridge_node DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_pdo_codec test/test_pdo_codec.cpp)
  target_link_libraries(test_pdo_codec pdo_codec)
endif()
ament_package()
