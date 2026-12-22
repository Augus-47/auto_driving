cmake_minimum_required(VERSION 3.8)
project(bag_convert)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()


add_executable(bag_convert_node 
  src/bag_convert.cpp
  src/utils.cpp
)
ament_target_dependencies(bag_convert_node 
    rclcpp 
    car_msg
)

add_executable(path_pub_node 
  src/path_data_pub_node.cpp
)
ament_target_dependencies(path_pub_node 
    rclcpp 
    geometry_msgs
    nav_msgs
)


include_directories(
  include
)

install(TARGETS 
  bag_convert_node
  path_pub_node
  DESTINATION lib/${PROJECT_NAME})

ament_auto_package(
  INSTALL_TO_SHARE
  launch
)
