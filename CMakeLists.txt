cmake_minimum_required(VERSION 3.8)
project(vision_nav)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(std_msgs REQUIRED)

find_package(OpenCV REQUIRED)
include_directories(${OpenCV_INCLUDE_DIRS})

add_executable(vision_nav_node src/vision_nav_node.cpp)
target_include_directories(vision_nav_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_compile_features(vision_nav_node PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17
ament_target_dependencies(
  vision_nav_node
  "rclcpp"
  "sensor_msgs"
  "geometry_msgs"
  "nav_msgs"
  "cv_bridge"
  "std_msgs"
)

target_link_libraries(vision_nav_node
  ${OpenCV_LIBS}
  ${cv_bridge_LIBRARIES}
)
ament_target_dependencies(vision_nav_node
  rclcpp sensor_msgs geometry_msgs nav_msgs cv_bridge std_msgs
)

install(TARGETS vision_nav_node
  DESTINATION lib/${PROJECT_NAME})

# --- 1. Install launch files ---
install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}/
)

# --- 2. Install model files (xacro dan gazebo) ---
install(
  FILES model/robot2.xacro
        model/field.xacro
  DESTINATION share/${PROJECT_NAME}/model/
)

# --- 3. Install model/meshes (STL, dll) ---
install(
  DIRECTORY model/meshes
  DESTINATION share/${PROJECT_NAME}/model/
)

# --- 4. Install world files ---
# Install SDF (field.sdf)
install(
  FILES world/field.sdf
  DESTINATION share/${PROJECT_NAME}/world/
)

# --- 5. Install parameters ---
install(
  DIRECTORY parameters
  DESTINATION share/${PROJECT_NAME}/
)

# --- 6. TAMBAHKAN INSTALL RVIZ DI SINI ---
# Pastikan kamu sudah membuat folder 'rviz' di dalam vision_nav dan menaruh asv_view.rviz di dalamnya
install(
  DIRECTORY rviz
  DESTINATION share/${PROJECT_NAME}/
)

# --- 7. Install Python scripts ---
# Tambahkan ground_truth_tf.py ke dalam daftar
install(
  FILES 
        scripts/config.py
        scripts/planner.py
        scripts/vision.py
        scripts/ground_truth_tf.py
        scripts/perception.py
        scripts/mission.py
        scripts/main.py
        scripts/gate_nav.py
  DESTINATION lib/${PROJECT_NAME}
  PERMISSIONS OWNER_READ OWNER_WRITE OWNER_EXECUTE GROUP_READ GROUP_EXECUTE WORLD_READ WORLD_EXECUTE
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()