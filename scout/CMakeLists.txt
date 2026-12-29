cmake_minimum_required(VERSION 3.8)
project(scout)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
  add_compile_options(-g)   # 
  add_compile_options(-O2)  # 后面可以改成O2
endif()


set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(OpenMP REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(Boost REQUIRED COMPONENTS system thread)
find_package(absl REQUIRED)
find_package(Ceres REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_geometry_msgs REQUIRED) # 可选，通常建议加上
find_package(scout_msg REQUIRED)

#find_package(rosidl_default_generators REQUIRED)
#find_package(action_msgs REQUIRED)
#添加消息文件和依赖
#rosidl_generate_interfaces(${PROJECT_NAME}
  #"action/Action1.action"
  #"msg/Demo.msg"
#  DEPENDENCIES sensor_msgs action_msgs   
#)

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

add_library(scout_core 
    src/branchmap.cpp 
    src/value_tables.cpp 
    src/compute.cpp
    src/submap.cpp
    src/scan.cpp
    src/scout.cpp
    src/grid2d.cpp
    src/pose_graph.cpp
    src/sensor/imu.cpp
    src/sensor/laser.cpp
    src/sensor/filter.cpp
)

target_link_libraries(scout_core PUBLIC
    OpenMP::OpenMP_CXX
    Eigen3::Eigen
    rclcpp::rclcpp
    sensor_msgs::sensor_msgs
    nav_msgs::nav_msgs
    Boost::system 
    Boost::thread
    absl::flat_hash_map
    Ceres::ceres
    tf2::tf2
    tf2_ros::tf2_ros
    geometry_msgs::geometry_msgs
    tf2_geometry_msgs::tf2_geometry_msgs
    scout_msg::scout_msg
)

target_include_directories(scout_core PUBLIC  #头文件
    ${CMAKE_CURRENT_SOURCE_DIR}/include    
    ${CMAKE_CURRENT_SOURCE_DIR}/include/sensor               
)


add_executable(main src/main.cpp)
target_link_libraries(main PRIVATE scout_core)
install(TARGETS main
  DESTINATION lib/${PROJECT_NAME}
)

add_executable(port src/stm32/port.cpp)
target_link_libraries(port PRIVATE scout_core)
install(TARGETS port
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
