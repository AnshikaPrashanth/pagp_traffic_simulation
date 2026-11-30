cmake_minimum_required(VERSION 3.10)
project(Parallel-Traffic-Simulation-Tests VERSION 1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(OpenMP REQUIRED)
find_package(Threads REQUIRED)

set(PROJECT_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/..)

set(INCLUDE_DIRS
    ${PROJECT_ROOT}/include
    ${PROJECT_ROOT}/include/city
    ${PROJECT_ROOT}/include/network
    ${PROJECT_ROOT}/include/traffic
    ${PROJECT_ROOT}/include/vehicle
    ${PROJECT_ROOT}/include/vehicles
    ${PROJECT_ROOT}/include/spatial
    ${PROJECT_ROOT}/include/parallel
    ${PROJECT_ROOT}/include/optimization
    ${PROJECT_ROOT}/include/benchmark
    ${PROJECT_ROOT}/include/monitoring
    ${PROJECT_ROOT}/include/gui
    ${PROJECT_ROOT}/include/common
    ${CMAKE_CURRENT_SOURCE_DIR}
)

set(ENGINE_SOURCES
    ${PROJECT_ROOT}/src/city/city.cpp
    ${PROJECT_ROOT}/src/city/intersection.cpp
    ${PROJECT_ROOT}/src/city/street.cpp
    ${PROJECT_ROOT}/src/common/logger.cpp
    ${PROJECT_ROOT}/src/common/types.cpp
    ${PROJECT_ROOT}/src/traffic/semaphore.cpp
    ${PROJECT_ROOT}/src/traffic/semaphore_controller.cpp
    ${PROJECT_ROOT}/src/vehicle/pathfinder.cpp
    ${PROJECT_ROOT}/src/vehicle/vehicle.cpp
    ${PROJECT_ROOT}/src/monitoring/metrics.cpp
    ${PROJECT_ROOT}/src/monitoring/metrics_collector.cpp
    ${PROJECT_ROOT}/src/spatial/spatial_hash.cpp
    ${PROJECT_ROOT}/src/vehicles/idm_mobil.cpp
    ${PROJECT_ROOT}/src/parallel/parallel_engine.cpp
    ${PROJECT_ROOT}/src/parallel/simd_physics.cpp
    ${PROJECT_ROOT}/src/parallel/adaptive_scheduler.cpp
    ${PROJECT_ROOT}/src/network/road_network.cpp
    ${PROJECT_ROOT}/src/optimization/adaptive_signal.cpp
    ${PROJECT_ROOT}/src/optimization/scenario_manager.cpp
    ${PROJECT_ROOT}/src/benchmark/benchmark_suite.cpp
)

set(TEST_SOURCES
    test_main.cpp
    common_types_test.cpp
    city_test.cpp
    traffic_test.cpp
    vehicle_test.cpp
    pathfinder_test.cpp
    microscopic_parallel_test.cpp
    network_benchmark_test.cpp
)

add_executable(run_tests ${TEST_SOURCES} ${ENGINE_SOURCES})

target_include_directories(run_tests PRIVATE ${INCLUDE_DIRS})

target_link_libraries(run_tests PRIVATE
    Threads::Threads
    OpenMP::OpenMP_CXX
)

add_executable(traffic_benchmark ${PROJECT_ROOT}/src/benchmark_main.cpp ${ENGINE_SOURCES})
target_include_directories(traffic_benchmark PRIVATE ${INCLUDE_DIRS})
target_link_libraries(traffic_benchmark PRIVATE
    Threads::Threads
    OpenMP::OpenMP_CXX
)

if(MSVC)
    target_compile_options(run_tests PRIVATE /MD /MP)
    target_compile_options(traffic_benchmark PRIVATE /MD /MP)
endif()
