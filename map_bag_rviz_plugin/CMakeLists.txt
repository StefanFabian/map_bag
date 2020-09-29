cmake_minimum_required(VERSION 3.16)
project(map_bag_rviz_plugin VERSION 1.0.0)
set(CMAKE_CXX_STANDARD 17)

if (CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif ()

find_package(ament_cmake REQUIRED)
find_package(map_bag_msgs REQUIRED)
find_package(map_bag_ros REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rviz_common REQUIRED)
find_package(rviz_ogre_vendor REQUIRED)
find_package(rviz_rendering REQUIRED)

# Qt comes from rviz_common: Qt5 on Jazzy, Qt6 on Lyrical.
set(CMAKE_INCLUDE_CURRENT_DIR ON)
set(CMAKE_AUTOMOC ON) # This setting causes Qt's "MOC" generation to happen automatically.

## Avoid Qt signals and slots defining "emit", "slots", etc.
add_definitions(-DQT_NO_KEYWORDS)

add_library(${PROJECT_NAME} SHARED
  include/map_bag_rviz_plugin/index_renderable.hpp
  include/map_bag_rviz_plugin/map_bag_display.hpp
  include/map_bag_rviz_plugin/map_bag_visual.hpp
  include/map_bag_rviz_plugin/map_visual.hpp
  src/helpers.hpp
  src/index_renderable.cpp
  src/map_bag_display.cpp
  src/map_bag_visual.cpp
  src/map_visual.cpp
)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_link_libraries(${PROJECT_NAME} PUBLIC
  ${map_bag_msgs_TARGETS}
  map_bag_ros::map_bag_ros
  rclcpp::rclcpp
  rviz_common::rviz_common
  rviz_ogre_vendor::OgreMain
  rviz_rendering::rviz_rendering
)

# Causes the visibility macros to use dllexport rather than dllimport,
# which is appropriate when building the dll but not consuming it.
target_compile_definitions(${PROJECT_NAME} PRIVATE "RVIZ_DEFAULT_PLUGINS_BUILDING_LIBRARY")

# prevent pluginlib from using boost
target_compile_definitions(${PROJECT_NAME} PUBLIC "PLUGINLIB__DISABLE_BOOST_FUNCTIONS")

# Display::update takes float instead of std::chrono::nanoseconds before 15.1.8, e.g., on Jazzy
if(rviz_common_VERSION VERSION_LESS 15.1.8)
  target_compile_definitions(${PROJECT_NAME} PUBLIC MAP_BAG_RVIZ_PLUGIN_FLOAT_UPDATE)
endif()

pluginlib_export_plugin_description_file(rviz_common plugin_description.xml)

## Avoid Qt signals and slots defining "emit", "slots", etc.
add_definitions(-DQT_NO_KEYWORDS)

# Install rules
install(
  DIRECTORY include/
  DESTINATION include
)

install(
  TARGETS ${PROJECT_NAME}
  EXPORT ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION include
)

install(
  FILES plugin_description.xml
  DESTINATION share/${PROJECT_NAME}
)

install(
  DIRECTORY icons
  DESTINATION share/${PROJECT_NAME}
)

#############
## Testing ##
#############

if(BUILD_TESTING)
  set(ament_cmake_clang_format_CONFIG_FILE "${CMAKE_SOURCE_DIR}/../.clang-format")
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()


ament_export_include_directories(include)
ament_export_targets(${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(
  map_bag_msgs
  map_bag_ros
  rclcpp
  rviz_common
  rviz_ogre_vendor
  rviz_rendering
)

ament_package()
