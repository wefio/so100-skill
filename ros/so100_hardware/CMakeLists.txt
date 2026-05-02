cmake_minimum_required(VERSION 3.8)
project(so100_hardware)

if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
else()
  message(WARNING "Compilation has only been tested with GCC/Clang")
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(controller_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(controller_manager_msgs REQUIRED)

# Build C++ hardware interface plugin
add_library(so100_hardware_interface SHARED
  src/so100_hardware_interface.cpp
)

ament_target_dependencies(so100_hardware_interface
  rclcpp
  rclcpp_lifecycle
  hardware_interface
  controller_interface
  pluginlib
)

# This causes the library to be built with -fPIC
ament_target_dependencies(so100_hardware_interface)

# Link against system libraries needed for socket/threading
target_link_libraries(so100_hardware_interface pthread)

# Register the plugin
pluginlib_export_plugin_description_file(
  hardware_interface
  so100_hardware_interface.xml
)

# Install targets
install(TARGETS so100_hardware_interface
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib
)

# Install Python bridge script (must use full source path to preserve filename)
install(PROGRAMS
  ${CMAKE_CURRENT_SOURCE_DIR}/src/so100_hardware_bridge.py
  ${CMAKE_CURRENT_SOURCE_DIR}/src/cube_state_publisher.py
  ${CMAKE_CURRENT_SOURCE_DIR}/src/spawn_random_cube.py
  DESTINATION lib/so100_hardware
  PERMISSIONS OWNER_READ OWNER_WRITE OWNER_EXECUTE GROUP_READ GROUP_EXECUTE WORLD_READ WORLD_EXECUTE
)

# Install config and launch
install(FILES
  config/so100_hardware.yaml
  config/so100_hardware_interface.yaml
  config/so100_ros2_control.urdf
  config/so100_sim_urdf.urdf
  config/so100_sim_visual_urdf.urdf
  DESTINATION share/${PROJECT_NAME}/config
)

install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

ament_package()
