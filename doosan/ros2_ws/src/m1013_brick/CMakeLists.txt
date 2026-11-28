cmake_minimum_required(VERSION 3.16)
project(m1013_brick)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(mujoco_ros2_control_plugins REQUIRED)
find_package(mujoco_vendor REQUIRED)

# Suction cup simulation plugin for mujoco_ros2_control
add_library(m1013_suction_plugin SHARED src/suction_plugin.cpp)
target_compile_features(m1013_suction_plugin PUBLIC cxx_std_17)
target_link_libraries(m1013_suction_plugin PUBLIC
  mujoco_ros2_control_plugins::mujoco_ros2_control_plugins
  mujoco::mujoco
  rclcpp::rclcpp
  ${std_msgs_TARGETS}
  pluginlib::pluginlib)
pluginlib_export_plugin_description_file(mujoco_ros2_control_plugins suction_plugin.xml)

install(TARGETS m1013_suction_plugin
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY launch config mujoco DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/brick_pick_drop.py scripts/io_suction_bridge.py scripts/move_to_a.py
  scripts/move_to_a_moveit.py
  scripts/move_to_b_moveit.py
  scripts/brick_pattern.py
  DESTINATION lib/${PROJECT_NAME})
# Python modules imported by the scripts above (not runnable on their own)
install(FILES scripts/robot_config.py scripts/robot_motion.py scripts/vacuum.py DESTINATION lib/${PROJECT_NAME})

ament_package()
