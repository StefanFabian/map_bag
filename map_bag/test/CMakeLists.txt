find_package(GTest REQUIRED)
include(CTest)
include(GoogleTest)

# Use RPATH instead of RUNPATH so the build-directory library is found before
# any previously installed version in LD_LIBRARY_PATH during test discovery.
set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} -Wl,--disable-new-dtags")

add_executable(test_math test_math.cpp)
target_link_libraries(test_math GTest::gtest_main ${PROJECT_NAME})
gtest_discover_tests(test_math)

add_executable(test_map test_map.cpp)
target_link_libraries(test_map GTest::gtest_main ${PROJECT_NAME})
gtest_discover_tests(test_map)

add_executable(test_map_bag test_map_bag.cpp)
target_link_libraries(test_map_bag GTest::gtest_main ${PROJECT_NAME})
gtest_discover_tests(test_map_bag)

add_executable(test_io test_io.cpp)
target_link_libraries(test_io GTest::gtest_main ${PROJECT_NAME})
gtest_discover_tests(test_io)

add_executable(test_derived_layers test_derived_layers.cpp)
target_link_libraries(test_derived_layers GTest::gtest_main ${PROJECT_NAME})
gtest_discover_tests(test_derived_layers)

add_executable(test_heightmap_integrator test_heightmap_integrator.cpp)
target_link_libraries(test_heightmap_integrator GTest::gtest_main ${PROJECT_NAME})
gtest_discover_tests(test_heightmap_integrator)

add_executable(test_patch test_patch.cpp)
target_link_libraries(test_patch GTest::gtest_main ${PROJECT_NAME})
gtest_discover_tests(test_patch)

add_executable(test_connected_region test_connected_region.cpp)
target_link_libraries(test_connected_region GTest::gtest_main ${PROJECT_NAME})
gtest_discover_tests(test_connected_region)

add_executable(test_data_layer test_data_layer.cpp)
target_link_libraries(test_data_layer GTest::gtest_main ${PROJECT_NAME})
gtest_discover_tests(test_data_layer)

add_executable(test_compression test_compression.cpp)
target_link_libraries(test_compression GTest::gtest_main ${PROJECT_NAME})
gtest_discover_tests(test_compression)

add_executable(test_multi_resolution test_multi_resolution.cpp)
target_link_libraries(test_multi_resolution GTest::gtest_main ${PROJECT_NAME})
gtest_discover_tests(test_multi_resolution)

add_executable(test_subsampled_layer test_subsampled_layer.cpp)
target_link_libraries(test_subsampled_layer GTest::gtest_main ${PROJECT_NAME})
gtest_discover_tests(test_subsampled_layer)

add_executable(test_map_transitions test_map_transitions.cpp)
target_link_libraries(test_map_transitions GTest::gtest_main ${PROJECT_NAME})
gtest_discover_tests(test_map_transitions)

add_executable(test_noise_models test_noise_models.cpp)
target_link_libraries(test_noise_models GTest::gtest_main ${PROJECT_NAME})
gtest_discover_tests(test_noise_models)

add_executable(test_sensor test_sensor.cpp)
target_link_libraries(test_sensor GTest::gtest_main ${PROJECT_NAME})
gtest_discover_tests(test_sensor)

add_executable(test_map_operations test_map_operations.cpp)
target_link_libraries(test_map_operations GTest::gtest_main ${PROJECT_NAME})
gtest_discover_tests(test_map_operations)

add_executable(test_sparse_lidar_integration test_sparse_lidar_integration.cpp)
target_link_libraries(test_sparse_lidar_integration GTest::gtest_main ${PROJECT_NAME})
gtest_discover_tests(test_sparse_lidar_integration)
