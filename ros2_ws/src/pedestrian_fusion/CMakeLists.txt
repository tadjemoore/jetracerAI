cmake_minimum_required(VERSION 3.8)
project(pedestrian_fusion)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# =====================
# Dependencies
# =====================
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(message_filters REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(image_transport REQUIRED)
find_package(PCL REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(OpenCV REQUIRED)
find_package(CUDA REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(nav_msgs REQUIRED)

# TensorRT
find_path(TENSORRT_INCLUDE_DIR NvInfer.h PATHS /usr/include /usr/lib/aarch64-linux-gnu)
find_library(TENSORRT_LIBRARY nvinfer PATHS /usr/lib/aarch64-linux-gnu)

include_directories(
  include
  ${PCL_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
  ${CUDA_INCLUDE_DIRS}
  ${TENSORRT_INCLUDE_DIR}
  /usr/local/include
  /usr/local/cuda/include
  /usr/include/aarch64-linux-gnu
)

link_directories(
  /usr/local/lib
  /usr/local/cuda/lib64
)

# =====================
# Component Libraries
# =====================

add_library(trt_inference src/trt_inference.cpp)
target_link_libraries(trt_inference 
  ${TENSORRT_LIBRARY}
  ${TENSORRT_PLUGIN}
  ${TENSORRT_ONNXPARSER}
  ${CUDA_LIBRARIES}
  cudart
)
ament_target_dependencies(trt_inference
  vision_msgs
  OpenCV
)
target_compile_features(trt_inference 
  PUBLIC cxx_std_17
)

add_library(lidar_processor 
  src/lidar_processor.cpp
)
ament_target_dependencies(lidar_processor
  sensor_msgs
  geometry_msgs
  rclcpp
)
target_compile_features(
  lidar_processor PUBLIC cxx_std_17
)

add_library(sensor_fusion 
  src/sensor_fusion.cpp
)
ament_target_dependencies(sensor_fusion
  vision_msgs
  geometry_msgs
  rclcpp
)
target_compile_features(sensor_fusion
  PUBLIC cxx_std_17
)

add_library(visualizer 
  src/visualizer.cpp
)
target_link_libraries(visualizer
  ${OpenCV_LIBRARIES}
)
ament_target_dependencies(visualizer
  vision_msgs
  geometry_msgs
  OpenCV
)
target_compile_features(visualizer
  PUBLIC cxx_std_17
)

add_library(pedestrian_ekf
  src/pedestrian_ekf.cpp
)
target_link_libraries(pedestrian_ekf
  Eigen3::Eigen
)
target_compile_features(pedestrian_ekf
  PUBLIC cxx_std_17
)

# =====================
# Main Executables
# =====================

add_executable(pedestrian_fusion_node 
  src/pedestrian_fusion_node.cpp
  src/pedestrian_avoidance.cpp
)

ament_target_dependencies(pedestrian_fusion_node
  rclcpp
  sensor_msgs
  std_msgs
  geometry_msgs
  vision_msgs
  message_filters
  cv_bridge
  image_transport
  pcl_conversions
  PCL
  tf2_ros
  tf2_geometry_msgs
  OpenCV
  visualization_msgs
  nav_msgs
)

target_link_libraries(pedestrian_fusion_node
  trt_inference
  lidar_processor
  sensor_fusion
  visualizer
  pedestrian_ekf
  ${OpenCV_LIBRARIES}
  ${CUDA_LIBRARIES}
  ${TENSORRT_LIBRARY}
  cudart
)

# Minimal version (for quick tests without all modules)
add_executable(pedestrian_fusion_node_minimal src/pedestrian_fusion_node_minimal.cpp)

ament_target_dependencies(pedestrian_fusion_node_minimal
  rclcpp
  std_msgs
  sensor_msgs
  geometry_msgs
  vision_msgs
  message_filters
  cv_bridge
  image_transport
  tf2_ros
  tf2_geometry_msgs
  OpenCV
  visualization_msgs
  nav_msgs
  PCL
  pcl_conversions
)

target_link_libraries(pedestrian_fusion_node_minimal
  ${OpenCV_LIBRARIES}
  ${CUDA_LIBRARIES}
  ${TENSORRT_LIBRARY}
  ${PCL_LIBRARIES}
  cudart
)

# =====================
# Installation
# =====================
install(TARGETS
  pedestrian_fusion_node
  pedestrian_fusion_node_minimal
  trt_inference
  lidar_processor
  sensor_fusion
  visualizer
  pedestrian_ekf
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME}/)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()