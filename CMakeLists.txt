cmake_minimum_required(VERSION 3.16)
project(SerialAnswer CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# 原版：你手敲的交互工具
add_executable(answer main.cpp)
target_compile_options(answer PRIVATE -Wall -Wextra)

# 自动挡：我接进去的那版（需要 aim_helper.hpp 在同一目录）
add_executable(answer_auto answer_auto.cpp)
target_include_directories(answer_auto PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_compile_options(answer_auto PRIVATE -Wall -Wextra)