cmake_minimum_required(VERSION 3.8)
project(rt_av_demo)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(std_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Stamped.msg"
  DEPENDENCIES std_msgs builtin_interfaces
)

# -O0 on purpose. burn_ms() must cost what it says it costs; at -O2 the
# optimiser reshapes the spin loop and the calibration drifts between
# machines, which would make the deadline numbers meaningless.
set(CMAKE_BUILD_TYPE Debug)

foreach(node lidar_driver obstacle_detector brake_controller load_node work_node)
  add_executable(${node} src/${node}.cpp)
  target_include_directories(${node} PRIVATE src)
  ament_target_dependencies(${node} rclcpp std_msgs)
  rosidl_target_interfaces(${node} ${PROJECT_NAME} "rosidl_typesupport_cpp")
  install(TARGETS ${node} DESTINATION lib/${PROJECT_NAME})
endforeach()

# The safety chain as components too (`composed:=true`): the same sources,
# built with RT_AV_DEMO_COMPONENT, which drops `main` and registers the class.
add_library(safety_components SHARED
  src/lidar_driver.cpp src/obstacle_detector.cpp src/brake_controller.cpp)
target_compile_definitions(safety_components PRIVATE RT_AV_DEMO_COMPONENT)
target_include_directories(safety_components PRIVATE src)
ament_target_dependencies(safety_components rclcpp rclcpp_components std_msgs)
rosidl_target_interfaces(safety_components ${PROJECT_NAME} "rosidl_typesupport_cpp")
rclcpp_components_register_nodes(safety_components
  "LidarDriver" "ObstacleDetector" "BrakeController")
install(TARGETS safety_components
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

ament_package()
