cmake_minimum_required(VERSION 3.16)
project(map_bag_ros VERSION 1.0.0)
set(CMAKE_CXX_STANDARD 17)

if (CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif ()

find_package(ament_cmake REQUIRED)
find_package(hector_math_ros REQUIRED)
find_package(map_bag REQUIRED)
find_package(map_bag_msgs REQUIRED)
find_package(hector_math_ros REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rosbag2_cpp REQUIRED)
find_package(rosbag2_transport REQUIRED)
find_package(rosbag2_storage REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(yaml-cpp REQUIRED)

###########
## Build ##
###########

set(SOURCES
        src/integrators/config.cpp
        src/message_conversions/map.cpp
        src/message_conversions/point_cloud.cpp
        src/map_bag_publisher.cpp
        src/map_bag_update_aggregator.cpp
        src/map_bag_subscriber.cpp
)
add_library(${PROJECT_NAME} SHARED ${SOURCES})
add_library(${PROJECT_NAME}::${PROJECT_NAME} ALIAS ${PROJECT_NAME})
target_include_directories(${PROJECT_NAME} PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
)
target_link_libraries(${PROJECT_NAME} PUBLIC
        map_bag::map_bag
        ${map_bag_msgs_TARGETS}
        hector_math_ros::hector_math_ros
        rclcpp::rclcpp
        ${sensor_msgs_TARGETS}
        tf2_eigen::tf2_eigen
        tf2_ros::tf2_ros
        ${visualization_msgs_TARGETS}
        yaml-cpp)

add_executable(map_bag_saver src/nodes/map_bag_saver.cpp)
target_link_libraries(map_bag_saver PRIVATE ${PROJECT_NAME})

add_executable(map_bag_viewer src/nodes/map_bag_viewer.cpp)
target_link_libraries(map_bag_viewer PRIVATE ${PROJECT_NAME})

add_executable(bag_processor src/nodes/bag_processor.cpp)
target_link_libraries(bag_processor PRIVATE ${PROJECT_NAME}
        rosbag2_cpp::rosbag2_cpp rosbag2_storage::rosbag2_storage rosbag2_transport::rosbag2_transport)

# --- Composable nodes ---
# mapping_node is registered as a component so it can be loaded into a shared container.
# rclcpp_components_register_node also generates and installs an equally-named standalone
# executable, preserving dual-mode use.
add_library(${PROJECT_NAME}_components SHARED
        src/mapper.cpp
        src/nodes/mapping_node.cpp
)
target_link_libraries(${PROJECT_NAME}_components PUBLIC ${PROJECT_NAME} rclcpp_components::component ${std_srvs_TARGETS})

rclcpp_components_register_node(${PROJECT_NAME}_components
        PLUGIN "map_bag_ros::MappingNode"
        EXECUTABLE mapping_node)

#############
## Install ##
#############

install(TARGETS ${PROJECT_NAME} EXPORT ${PROJECT_NAME}-targets
        LIBRARY DESTINATION lib
        ARCHIVE DESTINATION lib
        RUNTIME DESTINATION bin
)
install(TARGETS ${PROJECT_NAME}_components
        LIBRARY DESTINATION lib
        ARCHIVE DESTINATION lib
        RUNTIME DESTINATION bin
)
install(TARGETS bag_processor map_bag_viewer map_bag_saver
        RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(EXPORT ${PROJECT_NAME}-targets
        FILE ${PROJECT_NAME}-targets.cmake
        NAMESPACE ${PROJECT_NAME}::
        DESTINATION lib/cmake/${PROJECT_NAME}
)

install(DIRECTORY include/ DESTINATION include/)
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

#############
## Testing ##
#############

if (BUILD_TESTING)
  enable_testing()

  add_subdirectory(test)
endif (BUILD_TESTING)

ament_export_targets(${PROJECT_NAME}-targets)
ament_export_include_directories(include)
ament_export_dependencies(map_bag map_bag_msgs hector_math_ros rclcpp sensor_msgs tf2_eigen tf2_ros visualization_msgs yaml-cpp rclcpp_components)
ament_package()
