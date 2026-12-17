set(NANOSLAM_SOURCES
    icp/icp.c
    icp/icp_line.c
    ls-slam/circular-queue.c
    ls-slam/graph-based-slam.c
    ls-slam/heapsort.c
    ls-slam/rcm-sparse-matrix.c
    ls-slam/sparse-matrix.c
    ls-slam/utils_math.c
    occupancy.c
    peer_wire.c
    scan.c
    slam.c
    slam_graph.c
)
set(NANOSLAM_INCLUDES "." "icp" "ls-slam")

if(COMMAND idf_component_register)
    idf_component_register(SRCS ${NANOSLAM_SOURCES}
                           INCLUDE_DIRS ${NANOSLAM_INCLUDES}
                           REQUIRES esp_timer freertos heap log)
else()
    # Host build for unit tests:
    #   cmake -S components/nanoslam -B /tmp/nanoslam-build
    #   cmake --build /tmp/nanoslam-build && ctest --test-dir /tmp/nanoslam-build
    cmake_minimum_required(VERSION 3.16)
    project(nanoslam C)

    add_library(nanoslam STATIC ${NANOSLAM_SOURCES})
    target_include_directories(nanoslam PUBLIC ${NANOSLAM_INCLUDES})
    target_compile_features(nanoslam PUBLIC c_std_11)
    target_compile_options(nanoslam PRIVATE -Wall -Wextra)
    target_link_libraries(nanoslam PUBLIC m)

    enable_testing()
    add_executable(grid_tests tests/test_grid.c)
    target_link_libraries(grid_tests PRIVATE nanoslam)
    target_compile_options(grid_tests PRIVATE -UNDEBUG)
    add_test(NAME grid_tests COMMAND grid_tests)
    add_executable(peer_graph_tests tests/test_peer_graph.c)
    target_link_libraries(peer_graph_tests PRIVATE nanoslam)
    target_compile_options(peer_graph_tests PRIVATE -Wall -Wextra -UNDEBUG)
    add_test(NAME peer_graph_tests COMMAND peer_graph_tests)
    add_executable(peer_wire_tests tests/test_peer_wire.c)
    target_link_libraries(peer_wire_tests PRIVATE nanoslam)
    target_compile_options(peer_wire_tests PRIVATE -Wall -Wextra -UNDEBUG)
    add_test(NAME peer_wire_tests COMMAND peer_wire_tests)
    add_executable(nanoslam_tests tests/test_nanoslam.c)
    target_link_libraries(nanoslam_tests PRIVATE nanoslam)
    target_compile_options(nanoslam_tests PRIVATE -Wall -Wextra -UNDEBUG)
    target_compile_definitions(nanoslam_tests PRIVATE
        NANOSLAM_TEST_DATA="${CMAKE_CURRENT_SOURCE_DIR}/tests/data")
    add_test(NAME nanoslam_tests COMMAND nanoslam_tests)
endif()
if(NOT COMMAND idf_component_register)
    add_executable(horizontal_tests tests/test_horizontal.c ../../main/motion_history.c)
    target_include_directories(horizontal_tests PRIVATE ../../main)
    target_link_libraries(horizontal_tests PRIVATE nanoslam)
    target_compile_options(horizontal_tests PRIVATE -UNDEBUG)
    add_test(NAME horizontal_tests COMMAND horizontal_tests)
    if(MINGW)
        target_link_libraries(nanoslam PUBLIC winpthread)
    endif()
endif()
if(NOT COMMAND idf_component_register)
    add_executable(rotation_tests tests/test_rotation.c)
    target_link_libraries(rotation_tests PRIVATE nanoslam)
    target_compile_options(rotation_tests PRIVATE -UNDEBUG)
    add_test(NAME rotation_tests COMMAND rotation_tests)
endif()
