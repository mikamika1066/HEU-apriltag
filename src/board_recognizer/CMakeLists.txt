cmake_minimum_required(VERSION 3.16)
project(board_recognizer)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2 REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(interfaces REQUIRED)
find_package(OpenCV 4.5 REQUIRED COMPONENTS core imgproc calib3d aruco)

add_executable(board_recognizer_node
  src/board_detector.cpp
  src/recognizer_node.cpp
  src/main.cpp
)

target_compile_features(board_recognizer_node PRIVATE cxx_std_20)
ament_target_dependencies(board_recognizer_node PUBLIC
  rclcpp
  sensor_msgs
  geometry_msgs
  cv_bridge
  interfaces
  tf2)

target_include_directories(board_recognizer_node PRIVATE
  ${OpenCV_INCLUDE_DIRS}
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_link_libraries(board_recognizer_node PRIVATE ${OpenCV_LIBS})

install(TARGETS board_recognizer_node
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME})

ament_package()