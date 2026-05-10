cmake_minimum_required(VERSION 3.22.1)
set(CMAKE_BUILD_TYPE Debug)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

project(Gsim VERSION 1.0.0 LANGUAGES C CXX)
include(${PROJECT_SOURCE_DIR}/cmake/dependencies.cmake)

set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${PROJECT_SOURCE_DIR}/bin)

add_subdirectory(src)
add_subdirectory(examples)