cmake_minimum_required(VERSION 3.16)
project(image_basics LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "" FORCE)
endif()

# OpenCV 位置通过 -DOpenCV_DIR=<安装目录> 指定
find_package(OpenCV REQUIRED)
message(STATUS "OpenCV version : ${OpenCV_VERSION}")

# 多文件：main.cpp（流程与参数）+ image_basic.cpp（图片操作实现）
add_executable(image_basics
    src/main.cpp
    src/image_basic.cpp
)
target_include_directories(image_basics PRIVATE include ${OpenCV_INCLUDE_DIRS})
target_link_libraries(image_basics PRIVATE ${OpenCV_LIBS})

if(MINGW)
    target_link_options(image_basics PRIVATE -static-libgcc -static-libstdc++)
endif()

if(WIN32)
    add_custom_command(TARGET image_basics POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
                $<TARGET_RUNTIME_DLLS:image_basics> $<TARGET_FILE_DIR:image_basics>
        COMMAND_EXPAND_LISTS
        COMMENT "Copy OpenCV DLLs next to the executable"
    )
endif()
