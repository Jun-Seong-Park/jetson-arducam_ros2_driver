cmake_minimum_required(VERSION 3.17)
project(arducam_ros_driver)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS videoio core)
find_package(sensor_msgs REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(GST REQUIRED gstreamer-1.0 gstreamer-app-1.0 gstreamer-video-1.0)

add_executable(image_publish src/image_publish_node.cpp)
ament_target_dependencies(image_publish rclcpp sensor_msgs)
target_link_libraries(image_publish ${OpenCV_LIBRARIES})

add_executable(image_publish2 src/image_publish_node2.cpp)
ament_target_dependencies(image_publish2 rclcpp sensor_msgs)
target_include_directories(image_publish2 PRIVATE ${GST_INCLUDE_DIRS})
target_link_libraries(image_publish2 ${GST_LIBRARIES})

add_executable(image_publish3 src/image_publish_node3.cpp)
ament_target_dependencies(image_publish3 rclcpp sensor_msgs)
target_include_directories(image_publish3 PRIVATE ${GST_INCLUDE_DIRS})
target_link_libraries(image_publish3 ${GST_LIBRARIES})

add_executable(image_publish4 src/image_publish_node4.cpp)
ament_target_dependencies(image_publish4 rclcpp sensor_msgs)
target_include_directories(image_publish4 PRIVATE ${GST_INCLUDE_DIRS})
target_link_libraries(image_publish4 ${GST_LIBRARIES})

add_executable(image_publish5 src/image_publish_node5.cpp)
ament_target_dependencies(image_publish5 rclcpp sensor_msgs)
target_include_directories(image_publish5 PRIVATE ${GST_INCLUDE_DIRS})
target_link_libraries(image_publish5 ${GST_LIBRARIES})

add_executable(image_publish_nv12 src/image_publish_node_nv12.cpp)
ament_target_dependencies(image_publish_nv12 rclcpp sensor_msgs)
target_include_directories(image_publish_nv12 PRIVATE ${GST_INCLUDE_DIRS})
target_link_libraries(image_publish_nv12 ${GST_LIBRARIES})

install(TARGETS image_publish image_publish2 image_publish3 image_publish4 image_publish5 image_publish_nv12 DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY
        launch
        config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
