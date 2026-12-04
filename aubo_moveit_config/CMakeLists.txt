cmake_minimum_required(VERSION 3.22)
project(aubo_moveit_config)
set(CMAKE_CXX_STANDARD 17)

find_package(ament_cmake REQUIRED)
find_package(aubo_controllers REQUIRED)
find_package(moveit_core REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)

add_library(aubo_tcp_speed_adapter SHARED src/limit_a3_tcp_speed.cpp)
target_include_directories(aubo_tcp_speed_adapter PRIVATE ${aubo_controllers_INCLUDE_DIRS})
ament_target_dependencies(aubo_tcp_speed_adapter moveit_core pluginlib rclcpp)
pluginlib_export_plugin_description_file(moveit_core tcp_speed_adapter.xml)
install(TARGETS aubo_tcp_speed_adapter DESTINATION lib)

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME}
  PATTERN "setup_assistant.launch" EXCLUDE)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(FILES .setup_assistant DESTINATION share/${PROJECT_NAME})
ament_package()
