cmake_minimum_required(VERSION 3.16)
project(map_bag_msgs VERSION 1.0.0)
set(CMAKE_CXX_STANDARD 17)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)

################################################
## Declare ROS messages, services and actions ##
################################################

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Map.msg"
  "msg/MapBag.msg"
  "msg/MapBagUpdate.msg"
  "msg/MapBagUpdateEntry.msg"
  "msg/MapBagIndex.msg"
  "msg/MapIndex.msg"
  "msg/MapLayer.msg"
  "srv/GetMapBag.srv"
  "srv/SaveMapBag.srv"
  DEPENDENCIES
  geometry_msgs std_msgs
  ADD_LINTER_TESTS
)

ament_export_dependencies(rosidl_default_runtime)

ament_package()
