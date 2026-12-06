cmake_minimum_required(VERSION 3.16)
project(circle_count LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "" FORCE)
endif()

# OpenCV 位置通过 -DOpenCV_DIR=<安装目录> 指定
find_package(OpenCV REQUIRED)
message(STATUS "OpenCV version : ${OpenCV_VERSION}")

add_executable(circle_count src/main.cpp)
target_include_directories(circle_count PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(circle_count PRIVATE ${OpenCV_LIBS})

if(MINGW)
    target_link_options(circle_count PRIVATE -static-libgcc -static-libstdc++)
endif()

if(WIN32)
    add_custom_command(TARGET circle_count POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
                $<TARGET_RUNTIME_DLLS:circle_count> $<TARGET_FILE_DIR:circle_count>
        COMMAND_EXPAND_LISTS
        COMMENT "Copy OpenCV DLLs next to the executable"
    )
endif()
