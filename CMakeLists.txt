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

# exec and sources
add_executable(cooling_loop
    src/main.cpp
    src/controller.cpp
    src/pid.cpp
    src/can_bus.cpp
)

target_include_directories(cooling_loop PRIVATE src/)

# Libraries handling
find_package(Threads REQUIRED)
target_link_libraries(cooling_loop PRIVATE 
    Threads::Threads
    CLI11::CLI11
)
# External dependencies
include(FetchContent)

FetchContent_Declare(
    cli11
    GIT_REPOSITORY https://github.com/CLIUtils/CLI11.git
    GIT_TAG        v2.4.1
)
FetchContent_MakeAvailable(cli11)
