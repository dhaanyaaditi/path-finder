cmake_minimum_required(VERSION 3.16)
project(pathfinder VERSION 1.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

set(CMAKE_CXX_FLAGS_RELEASE "-O2 -DNDEBUG")
set(CMAKE_CXX_FLAGS_DEBUG   "-g -fsanitize=address,undefined")

include_directories(include)

set(SOURCES
    src/graph.cpp
    src/algorithms.cpp
    src/advanced_algorithms.cpp
    src/osm_parser.cpp
)

# Main binary
add_executable(pathfinder src/main.cpp ${SOURCES})

# Tests
add_executable(run_tests tests/test_main.cpp ${SOURCES})

enable_testing()
add_test(NAME unit_tests COMMAND run_tests)

install(TARGETS pathfinder DESTINATION bin)

message(STATUS "Build type: ${CMAKE_BUILD_TYPE}")
