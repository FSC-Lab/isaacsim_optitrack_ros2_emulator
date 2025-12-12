add_executable(isaacsim_optitrack_ros2_emulator_node
               isaacsim_optitrack_ros2_emulator_node.cpp)

# ament_target_dependencies(isaacsim_optitrack_ros2_emulator_node
#   rclcpp
#   std_msgs
#   geometry_msgs
# )

ament_target_dependencies(isaacsim_optitrack_ros2_emulator_node
  rclcpp
  std_msgs
  geometry_msgs
  fsc_autopilot_ros2_msgs
)

install(TARGETS isaacsim_optitrack_ros2_emulator_node DESTINATION lib/${PROJECT_NAME})