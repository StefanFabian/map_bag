find_package(GTest REQUIRED)
include(CTest)
include(GoogleTest)

add_executable(test_map_bag_communication test_map_bag_communication.cpp)
target_link_libraries(test_map_bag_communication GTest::gtest_main ${PROJECT_NAME})
gtest_discover_tests(test_map_bag_communication)

add_executable(test_config test_config.cpp)
target_link_libraries(test_config GTest::gtest_main ${PROJECT_NAME})
gtest_discover_tests(test_config)

add_executable(test_tf2_heightmap_integrator test_tf2_heightmap_integrator.cpp)
target_link_libraries(test_tf2_heightmap_integrator GTest::gtest_main ${PROJECT_NAME})
gtest_discover_tests(test_tf2_heightmap_integrator)
