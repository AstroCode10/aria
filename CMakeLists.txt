cmake_minimum_required(version 3.16)
project(ARIA VERSION 1.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(MSVC)
    add_compile_options(/W4)
else()
    add_compile_options(-Wall -Wextra -Wpedantic)
endif()

include_directories(include)
file(GLOBAL_RECURSE SOURCES "src/*cpp")
add_executable(ARIA main.cpp ${SOURCES})

find_package(Threads REQUIRED)
target_link_libraries(ARIA PRIVATE Threads::Threads)