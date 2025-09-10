cmake_minimum_required(VERSION 3.5)
project(rm_armor_detector)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(image_transport REQUIRED)
find_package(OpenCV REQUIRED)

include_directories(include ${OpenCV_INCLUDE_DIRS})

add_executable(detector_node src/detector_node.cpp src/armor_detector.cpp)
ament_target_dependencies(detector_node rclcpp sensor_msgs cv_bridge image_transport OpenCV)

target_link_libraries(detector_node
  ${OpenCV_LIBS}
  curl
)

install(TARGETS
  detector_node
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME})

ament_package()
