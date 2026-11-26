cmake_minimum_required(VERSION 3.0.2)
project(kf_simple)

add_compile_options(-std=c++11 -Wall)

find_package(catkin REQUIRED COMPONENTS roscpp sensor_msgs)
find_package(OpenCV REQUIRED COMPONENTS core imgproc video)

catkin_package()

include_directories(${catkin_INCLUDE_DIRS} ${OpenCV_INCLUDE_DIRS})

add_executable(kf_simple_node src/kf_simple_node.cpp)
target_link_libraries(kf_simple_node ${catkin_LIBRARIES} ${OpenCV_LIBS})
