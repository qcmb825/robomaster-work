cmake_minimum_required(VERSION 3.16)
project(outpost_state LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "" FORCE)
endif()

find_package(OpenCV REQUIRED)
message(STATUS "OpenCV version : ${OpenCV_VERSION}")

# 检测器（沿用上一阶段）
add_library(armor_detector STATIC src/armor_detector.cpp)
target_include_directories(armor_detector PUBLIC include ${OpenCV_INCLUDE_DIRS})
target_link_libraries(armor_detector PUBLIC ${OpenCV_LIBS})

# 位姿
add_library(pose STATIC src/pose.cpp)
target_include_directories(pose PUBLIC include ${OpenCV_INCLUDE_DIRS})
target_link_libraries(pose PUBLIC ${OpenCV_LIBS} armor_detector)

add_library(outpost_state_lib STATIC src/state_estimator.cpp)
 target_include_directories(outpost_state_lib PUBLIC include ${OpenCV_INCLUDE_DIRS})
 target_link_libraries(outpost_state_lib PUBLIC ${OpenCV_LIBS} armor_detector pose)

add_library(dist_filter STATIC src/distance_filter.cpp)
target_include_directories(dist_filter PUBLIC include)

add_executable(filter_test src/filter_test_main.cpp)
target_link_libraries(filter_test PRIVATE dist_filter)

add_executable(outpost_state src/main.cpp)
target_link_libraries(outpost_state PRIVATE armor_detector pose outpost_state_lib dist_filter ${OpenCV_LIBS})

# 探针（只用于前期摸底）
add_executable(probe src/probe_main.cpp)
target_link_libraries(probe PRIVATE armor_detector pose ${OpenCV_LIBS})

if(WIN32)
    add_custom_command(TARGET probe POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
                $<TARGET_RUNTIME_DLLS:probe> $<TARGET_FILE_DIR:probe>
        COMMAND_EXPAND_LISTS
        COMMENT "Copy OpenCV DLLs next to the executable"
    )
endif()



