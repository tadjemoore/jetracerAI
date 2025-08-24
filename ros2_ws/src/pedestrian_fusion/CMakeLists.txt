cmake_minimum_required(VERSION 3.8)
project(pedestrian_fusion)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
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

# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

include_directories(
  include
  ${PCL_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
  ${CUDA_INCLUDE_DIRS}
  /usr/local/include
  /usr/local/cuda/include
  /usr/include/aarch64-linux-gnu
)

link_directories(
  /usr/local/lib
  /usr/local/cuda/lib64
)

# TensorRT 10
find_path(TENSORRT_INCLUDE_DIR NvInfer.h
  PATHS /usr/lib/aarch64-linus-gnu
)
find_library(TENSORRT_LIBRARY nvinfer
  PATHS /usr/lib/aarch64-linux-gnu
)
include_directories(${TENSORRT_INCLUDE_DIR})

add_executable(pedestrian_fusion_node 
  src/pedestrian_fusion_node.cpp
  src/pedestrian_ekf.cpp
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
  ${OpenCV_LIBRARIES}
  ${CUDA_LIBRARIES}
  ${TENSORRT_LIBRARY}
  ${NVONNXPARSER_LIBRARY}
  jetson-inference
  jetson-utils
  cudart
  Eigen3::Eigen
)

# Add minimal version for testing
add_executable(pedestrian_fusion_node_minimal src/pedestrian_fusion_node_minimal.cpp)
target_include_directories(pedestrian_fusion_node_minimal PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(pedestrian_fusion_node_minimal PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17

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

install(TARGETS pedestrian_fusion_node pedestrian_fusion_node_minimal
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}/
)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -Who-pedantic)
ednif()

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

ament_package()
