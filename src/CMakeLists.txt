file(GLOB_RECURSE SOURCES "${CMAKE_CURRENT_SOURCE_DIR}/*.cpp")
file(GLOB_RECURSE HEADERS "${CMAKE_CURRENT_SOURCE_DIR}/*.hpp")

set(INCLUDE_DIRS    ${CMAKE_CURRENT_SOURCE_DIR}
                    ${CMAKE_CURRENT_SOURCE_DIR}/collision
                    ${CMAKE_CURRENT_SOURCE_DIR}/helper
                    ${CMAKE_CURRENT_SOURCE_DIR}/dynamics
                    ${CMAKE_CURRENT_SOURCE_DIR}/contact
                    ${CMAKE_CURRENT_SOURCE_DIR}/graphics)
include_directories(${INCLUDE_DIRS})

add_library(corelibs ${SOURCES} ${HEADERS})

target_link_libraries(corelibs PUBLIC dep_libs)
target_include_directories(corelibs PUBLIC ${INCLUDE_DIRS})