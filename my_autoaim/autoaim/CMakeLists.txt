cmake_minimum_required(VERSION 3.8)
project(autoaim)

# 查找必要的 ROS2 包
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(image_transport REQUIRED)
find_package(geometry_msgs REQUIRED)

# 查找 OpenCV
find_package(OpenCV REQUIRED)

# 添加可执行文件
# 假设你的主程序文件是 src/autoaim_node.cpp
# 它会和 tracker.cpp 一起编译
add_executable(autoaim_node
  src/autoaim_node.cpp
  src/tracker.cpp
)

# 链接依赖项
ament_target_dependencies(autoaim_node
  rclcpp
  sensor_msgs
  cv_bridge
  image_transport
  geometry_msgs
)

# 链接 OpenCV 库
target_link_libraries(autoaim_node ${OpenCV_LIBRARIES})

# 指定头文件目录
target_include_directories(autoaim_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

# 安装可执行文件
install(TARGETS
  autoaim_node
  DESTINATION lib/${PROJECT_NAME}
)

# 安装 launch 文件
install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}/
)

# 安装头文件
install(
    DIRECTORY include/
    DESTINATION include
)

ament_package()
