cmake_minimum_required(VERSION 3.16)
project(armor_static LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "" FORCE)
endif()

# OpenCV 位置由 OpenCV_DIR 指定，例如：
#   cmake -S . -B build -G Ninja -DOpenCV_DIR=D:/opencv/install
find_package(OpenCV REQUIRED)

message(STATUS "OpenCV version : ${OpenCV_VERSION}")
message(STATUS "OpenCV include : ${OpenCV_INCLUDE_DIRS}")

add_executable(armor_static
    src/main.cpp
    src/armor_detector.cpp
)
target_include_directories(armor_static PRIVATE include ${OpenCV_INCLUDE_DIRS})
target_link_libraries(armor_static PRIVATE ${OpenCV_LIBS})

if(MINGW)
    target_link_options(armor_static PRIVATE -static-libgcc -static-libstdc++)
endif()

# Windows 下把运行需要的 OpenCV DLL 复制到 exe 同目录，避免"换个终端就跑不起来"
if(WIN32)
    add_custom_command(TARGET armor_static POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
                $<TARGET_RUNTIME_DLLS:armor_static> $<TARGET_FILE_DIR:armor_static>
        COMMAND_EXPAND_LISTS
        COMMENT "Copy OpenCV DLLs next to the executable"
    )
endif()
