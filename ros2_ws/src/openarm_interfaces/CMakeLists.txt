cmake_minimum_required(VERSION 3.8)
project(openarm_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "action/PickPlaceSegment.action"
)

ament_package()
