cmake_minimum_required(VERSION 3.8)
project(mass_perception)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# C++17
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(image_transport REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(message_filters REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED COMPONENTS common)
find_package(OpenCV REQUIRED)

# Include directories
include_directories(
  include
  ${EIGEN3_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
)

set(DEPENDENCIES
  rclcpp
  std_msgs
  sensor_msgs
  geometry_msgs
  nav_msgs
  visualization_msgs
  tf2
  tf2_ros
  tf2_msgs
  tf2_geometry_msgs
  cv_bridge
  image_transport
  pcl_conversions
  message_filters
)

# =====================================================
# Library: Evidence Theory (Dempster-Shafer)
# =====================================================
add_library(evidence_theory SHARED
  src/evidence_theory.cpp
)
target_include_directories(evidence_theory PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(evidence_theory ${DEPENDENCIES})

# =====================================================
# Library: Grid Map
# =====================================================
add_library(grid_map SHARED
  src/grid_map.cpp
)
target_include_directories(grid_map PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(grid_map evidence_theory)
ament_target_dependencies(grid_map ${DEPENDENCIES})

# =====================================================
# Library: Sensor Models
# =====================================================
add_library(sensor_models SHARED
  src/sensor_models.cpp
)
target_include_directories(sensor_models PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(sensor_models ${OpenCV_LIBS})
ament_target_dependencies(sensor_models ${DEPENDENCIES})

# =====================================================
# Library: Dynamic Target Discriminator
# =====================================================
add_library(target_discriminator SHARED
  src/target_discriminator.cpp
)
target_include_directories(target_discriminator PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(target_discriminator evidence_theory grid_map)
ament_target_dependencies(target_discriminator ${DEPENDENCIES})

# =====================================================
# Library: Data Compression
# =====================================================
add_library(data_compression SHARED
  src/data_compression.cpp
)
target_include_directories(data_compression PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(data_compression evidence_theory grid_map)
ament_target_dependencies(data_compression ${DEPENDENCIES})

# =====================================================
# Node: Multi-Sensor Fusion Node
# =====================================================
add_executable(sensor_fusion_node
  src/sensor_fusion_node.cpp
)
target_link_libraries(sensor_fusion_node
  evidence_theory
  grid_map
  sensor_models
  ${PCL_LIBRARIES}
  ${OpenCV_LIBS}
)
ament_target_dependencies(sensor_fusion_node ${DEPENDENCIES})

# =====================================================
# Node: Grid Map Publisher Node
# =====================================================
add_executable(grid_map_node
  src/grid_map_node.cpp
)
target_link_libraries(grid_map_node
  evidence_theory
  grid_map
)
ament_target_dependencies(grid_map_node ${DEPENDENCIES})

# =====================================================
# Node: Dynamic Target Identification Node
# =====================================================
add_executable(target_identification_node
  src/target_identification_node.cpp
)
target_link_libraries(target_identification_node
  evidence_theory
  grid_map
  target_discriminator
)
ament_target_dependencies(target_identification_node ${DEPENDENCIES})

# =====================================================
# Node: Data Compression Node
# =====================================================
add_executable(data_compression_node
  src/data_compression_node.cpp
)
target_link_libraries(data_compression_node
  evidence_theory
  grid_map
  data_compression
)
ament_target_dependencies(data_compression_node ${DEPENDENCIES})

# =====================================================
# Install
# =====================================================
install(TARGETS
  evidence_theory
  grid_map
  sensor_models
  target_discriminator
  data_compression
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(TARGETS
  sensor_fusion_node
  grid_map_node
  target_identification_node
  data_compression_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

# Install Python visualization scripts
install(PROGRAMS
  scripts/mass_viz_chinese.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
