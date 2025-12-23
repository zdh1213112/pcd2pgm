cmake_minimum_required(VERSION 3.5)
project(pcd2pgm)

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(pcl_ros REQUIRED)

# PCL components
find_package(PCL 1.8 REQUIRED COMPONENTS common io filters)

# Include directories
include_directories(
  ${PCL_INCLUDE_DIRS}
)

# 创建可执行文件
add_executable(pcd2pgm src/pcd2pgm.cpp)
target_include_directories(pcd2pgm PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(pcd2pgm PUBLIC c_std_99 cxx_std_14)

ament_target_dependencies(pcd2pgm
  rclcpp
  nav_msgs
  sensor_msgs
  pcl_conversions
  pcl_ros
)

# 安装可执行文件
install(TARGETS pcd2pgm
  DESTINATION lib/${PROJECT_NAME}
)

# 安装启动文件（如果有）
if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/launch)
  install(DIRECTORY launch/
    DESTINATION share/${PROJECT_NAME}/launch
  )
endif()

# 安装package.xml
#install(
 # DIRECTORY include/
 # DESTINATION include/
#)

ament_package()
