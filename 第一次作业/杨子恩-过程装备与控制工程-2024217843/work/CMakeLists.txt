cmake_minimum_required(VERSION 3.10)
project(OpenCV_Eigen_Test)


# 查找 OpenCV 和 Eigen
find_package(OpenCV REQUIRED)
find_package(Eigen3 REQUIRED)

# 添加可执行文件
add_executable(main main.cpp)

# 链接库
target_link_libraries(main ${OpenCV_LIBS})
target_include_directories(main PRIVATE ${EIGEN3_INCLUDE_DIR})
#:)
#请build/main来运行程序:)