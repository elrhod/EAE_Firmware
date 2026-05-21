cmake_minimum_required(VERSION 3.16)

project(EAE_Firmware LANGUAGES CXX)

# c++ standard
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# set as debug for now
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Debug)
endif()

# make sure all warnings are reported
add_compile_options(-Wall -Wextra -Wpedantic) 

# dependencies
find_package(Threads REQUIRED)

include(FetchContent)

# CL11 - Dependency for the arg parse
FetchContent_Declare(
    cli11
    GIT_REPOSITORY https://github.com/CLIUtils/CLI11.git
    GIT_TAG        v2.4.1
)
FetchContent_MakeAvailable(cli11)

# Gtest - Dependency for the google unit test
FetchContent_Declare(
    googletest
    GIT_REPOSITORY https://github.com/google/googletest.git
    GIT_TAG        v1.14.0
)
set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)
FetchContent_MakeAvailable(googletest)

# cooling_core is the core library used by simulation and test
add_library(cooling_core STATIC
    src/controller.cpp
    src/pid.cpp
    src/can_bus.cpp
)
target_include_directories(cooling_core PUBLIC src/)
target_link_libraries(cooling_core PUBLIC Threads::Threads)

# cooling_loop is the main simulation
add_executable(cooling_loop src/main.cpp)
target_link_libraries(cooling_loop PRIVATE cooling_core CLI11::CLI11)

# Unit Test
enable_testing()

add_executable(tests
    tests/test_state_machine.cpp
    tests/test_pid.cpp
    tests/test_can_bus.cpp
)
target_link_libraries(tests PRIVATE cooling_core GTest::gtest_main)
 
include(GoogleTest)
gtest_discover_tests(tests)
