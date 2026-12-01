cmake_minimum_required(VERSION 3.10)
project(2range_image_border_extraction)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# 生成 compile_commands.json，让 VSCode 的 C/C++ 插件拿到和编译器完全一致的头文件路径
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(PCL REQUIRED)

# RangeImageVisualizer/ImageViewer 的 vtkContext2D 需要 ContextOpenGL2 后端，
# PCL 的 PCL_LIBRARIES 不会自动带上它，必须显式链接，否则渲染时段错误。
find_package(VTK QUIET COMPONENTS RenderingContextOpenGL2)

include_directories(${PCL_INCLUDE_DIRS})
link_directories(${PCL_LIBRARY_DIRS})
add_definitions(${PCL_DEFINITIONS})

add_executable(range_image_border_extraction range_image_border_extraction.cpp)
target_link_libraries(range_image_border_extraction ${PCL_LIBRARIES})
if(TARGET VTK::RenderingContextOpenGL2)
  target_link_libraries(range_image_border_extraction VTK::RenderingContextOpenGL2)
else()
  target_link_libraries(range_image_border_extraction vtkRenderingContextOpenGL2)
endif()
