cmake_minimum_required(VERSION 3.16)
project(address_book LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "" FORCE)
endif()

# 多文件项目：main.cpp（菜单与流程）+ contact.cpp（数据结构、文件读写）
add_executable(address_book
    src/main.cpp
    src/contact.cpp
)

target_include_directories(address_book PRIVATE include)

if(MINGW)
    target_link_options(address_book PRIVATE -static)
endif()

# 运行时必须从项目根目录启动（contacts.txt 在根目录）
# 这里只在构建时提示一句，不复制文件，避免覆盖用户已编辑的 contacts.txt
add_custom_command(TARGET address_book POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E echo "Run it from the project root: ./build/address_book"
    COMMENT "Reminder: contacts.txt lives in the project root"
)
