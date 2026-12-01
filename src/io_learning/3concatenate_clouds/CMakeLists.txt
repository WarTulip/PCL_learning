cmake_minimum_required(VERSION 3.10)
project(3concatenate_clouds)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# 生成 compile_commands.json，让 VSCode 的 C/C++ 插件拿到和编译器完全一致的头文件路径
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(PCL REQUIRED)

include_directories(${PCL_INCLUDE_DIRS})
link_directories(${PCL_LIBRARY_DIRS})
add_definitions(${PCL_DEFINITIONS})

add_executable(concatenate_clouds concatenate_clouds.cpp)
target_link_libraries(concatenate_clouds ${PCL_LIBRARIES})