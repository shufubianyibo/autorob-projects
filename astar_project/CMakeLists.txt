cmake_minimum_required(VERSION 3.16)

project(autorob_project1 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(Threads REQUIRED)

add_executable(autorob_runtime
    src/main.cpp
    src/hub.cpp
    src/rosbridge_server.cpp
    src/middleware/json.cpp
    src/heap_sort_node.cpp
    src/map.cpp
    src/astar_node.cpp
)
target_include_directories(autorob_runtime PRIVATE include)
target_link_libraries(autorob_runtime PRIVATE Threads::Threads)

# Ordinary one-shot external TCP/JSON client.
add_executable(map_publisher src/map_publisher.cpp)
target_include_directories(map_publisher PRIVATE include)
