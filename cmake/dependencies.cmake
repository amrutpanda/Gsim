cmake_minimum_required(VERSION 3.22)
include(FetchContent)

# Put all dependencies in build/deps
set(FETCHCONTENT_UPDATES_DISCONNECTED ON)
set(CMAKE_DOWNLOAD_PROGRESS ON)
set(FETCHCONTENT_BASE_DIR ${CMAKE_BINARY_DIR}/deps)
set(FETCHCONTENT_QUIET OFF)
# -----------------------------
# raylib
# -----------------------------
message("-- Fetching raylib")
# FetchContent_Declare(
#     raylib
#     URL https://codeload.github.com/raysan5/raylib/zip/refs/tags/5.5
# )
FetchContent_Declare(
    raylib
    GIT_REPOSITORY https://github.com/raysan5/raylib.git
    GIT_TAG 5.5
    GIT_PROGRESS TRUE
    GIT_SHALLOW TRUE
)
# Disable examples/games to speed up
set(BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
set(BUILD_GAMES OFF CACHE BOOL "" FORCE)

FetchContent_MakeAvailable(raylib)

# -----------------------------
# raylib-cpp
# -----------------------------
message("-- Fetching raylib-cpp")
FetchContent_Declare(
    raylib_cpp
    GIT_REPOSITORY https://github.com/RobLoach/raylib-cpp.git
    GIT_TAG master
    GIT_PROGRESS TRUE
    GIT_SHALLOW TRUE
)
set(BUILD_DOCS OFF CACHE BOOL "" FORCE)
set(BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
set(BUILD_RAYLIB_CPP_EXAMPLES OFF CACHE BOOL "" FORCE)
FetchContent_MakeAvailable(raylib_cpp)

# -----------------------------
# COAL
# -----------------------------
message("-- Finding COAL")
list(APPEND CMAKE_PREFIX_PATH "/home/amrut/Files/C++/coal/install")
find_package(coal REQUIRED)
message( "-- Found Coal: ${coal_FOUND}")

# --------------------------------
# ZeroMQ
# --------------------------------

# message("-- Finding ZeroMQ")
# find_package(ZeroMQ REQUIRED)
# message("-- Found ZeroMQ: ${ZeroMQ_FOUND}")

# -----------------------------
# Aggregate into a single interface target 'libs'
# -----------------------------
add_library(dep_libs INTERFACE)

# Link all libraries
target_link_libraries(dep_libs
    INTERFACE
        raylib
        raylib_cpp   # optional, if you want C++ wrapper
        coal::coal
        zmq
)

# Add include directories for targets that don't export them
# target_include_directories(dep_libs
#     INTERFACE
#         ${raylib_cpp_SOURCE_DIR}/include   # raylib-cpp
#         ${libccd_SOURCE_DIR}/include       # libccd
# )
