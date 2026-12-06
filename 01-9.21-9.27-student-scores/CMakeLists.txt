cmake_minimum_required(VERSION 3.16)
project(student_scores LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "" FORCE)
endif()

add_executable(student_scores src/main.cpp)

# MinGW 下把 libstdc++/libgcc/winpthread 静态链接进去，拷到别处也能直接跑
if(MINGW)
    target_link_options(student_scores PRIVATE -static)
endif()

message(STATUS "build type      : ${CMAKE_BUILD_TYPE}")
message(STATUS "compiler        : ${CMAKE_CXX_COMPILER_ID} ${CMAKE_CXX_COMPILER_VERSION}")
