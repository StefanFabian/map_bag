cmake_minimum_required(VERSION 3.16)
project(map_bag VERSION 1.0.0 LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)

option(BUILD_BENCHMARKS "Build benchmarks" ON)

find_package(ament_cmake QUIET)
find_package(hector_math REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(zstd REQUIRED)
find_package(catkin QUIET)

if (catkin_FOUND)
  catkin_package(
    INCLUDE_DIRS include
    DEPENDS Eigen3
  )
endif()

###########
## Build ##
###########

set(SOURCES
  src/_internal/defs.cpp
  src/_internal/map_bag_writer.cpp
  src/_internal/map_layer_writer.cpp
  src/_internal/map_writer.cpp
  src/events/map_bag_listener.cpp
  src/events/map_bag_update_provider.cpp
  src/events/map_layer_update_provider.cpp
  src/events/map_update_provider.cpp
  src/events/subscription.cpp
  src/integrators/heightmap_integrator.cpp
  src/integrators/sensor.cpp
  src/integrators/wavefront/candidate_manager.cpp
  src/integrators/wavefront/candidate_patch.cpp
  src/integrators/wavefront/connected_region.cpp
  src/integrators/wavefront/integration/sparse_lidar_integration.cpp
  src/integrators/wavefront/map_operations.cpp
  src/integrators/wavefront/patch_operations.cpp
  src/integrators/wavefront/wavefront_integrator.cpp
  src/integrators/wavefront/wavefront_patch.cpp
  src/layers/default/mean_filtered_layer.cpp
  src/layers/default/obstacle_distance_layer.cpp
  src/layers/default/step_layer.cpp
  src/layers/default/subsampled_layer.cpp
  src/layers/derived_layer.cpp
  src/layers/layer_base.cpp
  src/layers/map_layer.cpp
  src/layers/writable_layer.cpp
  src/math/index.cpp
  src/math/statistics.cpp
  src/compression/layer_compressor.cpp
  src/compression/predictive_quantisation.cpp
  src/compression/raw_zstd.cpp
  src/compression/zstd_helpers.cpp
  src/map.cpp
  src/io.cpp
  src/map_bag.cpp
)

add_library(${PROJECT_NAME} SHARED ${SOURCES})
add_library(${PROJECT_NAME}::${PROJECT_NAME} ALIAS ${PROJECT_NAME})
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(${PROJECT_NAME}
  PUBLIC hector_math::hector_math Eigen3::Eigen
  PRIVATE $<BUILD_INTERFACE:zstd::libzstd_shared>
)

#############
## Install ##
#############

install(TARGETS ${PROJECT_NAME} EXPORT ${PROJECT_NAME}-targets
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(EXPORT ${PROJECT_NAME}-targets
  FILE ${PROJECT_NAME}-targets.cmake
  NAMESPACE ${PROJECT_NAME}::
  DESTINATION lib/cmake/${PROJECT_NAME}
)
install(DIRECTORY include/ DESTINATION include)

#############
## Testing ##
#############

if (BUILD_TESTING)
  enable_testing()

  add_subdirectory(test)
endif (BUILD_TESTING)

###############
## Benchmark ##
###############

find_package(benchmark QUIET)
if (BUILD_BENCHMARKS AND benchmark_FOUND)
  add_executable(benchmark_access benchmark/access.cpp)
  target_link_libraries(benchmark_access PRIVATE ${PROJECT_NAME} benchmark)

  add_executable(benchmark_compression benchmark/compression.cpp)
  target_link_libraries(benchmark_compression PRIVATE ${PROJECT_NAME} benchmark)

  install(TARGETS benchmark_access benchmark_compression RUNTIME DESTINATION lib/${PROJECT_NAME})
endif()


if (ament_cmake_FOUND)
  ament_export_targets(${PROJECT_NAME}-targets)
  ament_export_include_directories(include)
  ament_export_dependencies(hector_math Eigen3)
  ament_package()
endif()
