cmake_minimum_required(VERSION 3.14)
project(GeometryLib VERSION 1.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Library
add_library(GeometryLib SHARED src/GeometryLib.cpp)
target_include_directories(GeometryLib PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_compile_definitions(GeometryLib PRIVATE GeometryLib_EXPORTS)

# Testing
include(FetchContent)
FetchContent_Declare(
  googletest
  URL https://github.com/google/googletest/archive/refs/heads/main.zip
)
set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
FetchContent_MakeAvailable(googletest)

enable_testing()

add_executable(GeometryLibTests
    tests/VectorTests.cpp
    tests/MatrixTests.cpp
    tests/1-M/SegmentTests.cpp
    tests/1-M/LineTests.cpp
    tests/1-M/RayTests.cpp
    tests/builders/RandomTests.cpp
    tests/builders/ConstantTests.cpp
    tests/builders/IdentityTests.cpp
    tests/builders/PointTests.cpp
    tests/builders/PointFromAngleTests.cpp
    tests/builders/ReflectionTests.cpp
    tests/builders/AngleTests.cpp
    tests/SVDSolverTests.cpp
    tests/IntersectionTests.cpp
    tests/dynamic/DynamicObjTests.cpp
    tests/dynamic/DependencyGraphTests.cpp
    tests/dynamic/PointTests.cpp
    tests/dynamic/DAngleTests.cpp
    tests/1-M/dynamic/DLineTests.cpp
    tests/1-M/dynamic/DSegmentTests.cpp
    tests/1-M/dynamic/DRayTests.cpp
    tests/1-M/dynamic/DBisectorTests.cpp
    tests/1-M/dynamic/DParallelTests.cpp
    tests/1-M/dynamic/DOrthogonalTests.cpp
    tests/1-M/dynamic/DPolarLineTests.cpp
    tests/dynamic/DIntersectPointTests.cpp
    tests/dynamic/DDistancePointTests.cpp
    tests/dynamic/DReflectionPointTests.cpp
    tests/dynamic/HierarchyTests.cpp
    tests/2-M/CircleTests.cpp
    tests/2-M/EllipseTests.cpp
    tests/2-M/HyperbolaTests.cpp
    tests/2-M/ParabolaTests.cpp
    tests/2-M/DynamicCircleTests.cpp
    tests/2-M/DynamicPlaneTests.cpp
    tests/builders/CircleBuilderTests.cpp
    tests/2-M/PlaneTests.cpp
    tests/2-M/PolygonTests.cpp
    tests/builders/PlaneBuilderTests.cpp
    tests/builders/PolygonBuilderTests.cpp
    tests/SpaceSolverTests.cpp
    tests/2-M/2DTests.cpp
    tests/2-M/ConicTests.cpp
    tests/builders/intersections/LinearConicTests.cpp
    tests/builders/intersections/ConicConicTests.cpp
    tests/builders/intersections/CircleConicTests.cpp
    tests/builders/intersections/PolygonConicTests.cpp
    tests/builders/intersections/LinearPolygonTests.cpp
    tests/builders/BoundaryPointTests.cpp
    tests/dynamic/DConicIntersectTests.cpp
    tests/dynamic/DBoundaryPointTests.cpp
    tests/2-M/PointInFigurePolygonTests.cpp
    tests/2-M/PointInFigureConicTests.cpp
    tests/dynamic/DPointInFigureTests.cpp
    tests/dynamic/DPointFromAngleTests.cpp
    tests/dynamic/DynamicPoolTests.cpp
)
target_link_libraries(GeometryLibTests PRIVATE GeometryLib GTest::gtest_main)
add_test(NAME GeometryLibTests COMMAND GeometryLibTests)

# Benchmarking (Optional)
option(BUILD_BENCHMARKS "Build library benchmarks" OFF)

if(BUILD_BENCHMARKS)
    FetchContent_Declare(
      google_benchmark
      URL https://github.com/google/benchmark/archive/refs/tags/v1.8.3.zip
    )
    FetchContent_MakeAvailable(google_benchmark)

    # Fetch Eigen for benchmark comparison
    FetchContent_Declare(
      eigen
      GIT_REPOSITORY https://gitlab.com/libeigen/eigen.git
      GIT_TAG 3.4.0
    )
    FetchContent_MakeAvailable(eigen)

    add_executable(GeometryLibBenchmark benchmarks/Benchmark.cpp)
    target_link_libraries(GeometryLibBenchmark PRIVATE GeometryLib benchmark::benchmark Eigen3::Eigen)

    add_executable(SVDSolverBenchmark benchmarks/SVDSolverBenchmarks.cpp)
    target_link_libraries(SVDSolverBenchmark PRIVATE GeometryLib benchmark::benchmark Eigen3::Eigen)
endif()

# Documentation (Doxygen XML generation)
find_package(Doxygen QUIET)
if(DOXYGEN_FOUND)
    add_custom_target(doxygen_xml
        COMMAND ${DOXYGEN_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/docs/Doxyfile
        WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
        COMMENT "Generating Doxygen XML documentation"
        VERBATIM
    )
endif()

