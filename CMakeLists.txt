cmake_minimum_required(VERSION 3.16)
project(autoaim_demo LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(Threads REQUIRED)

add_executable(autoaim_demo main.cpp)
target_include_directories(autoaim_demo PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/BevyBridge)
target_compile_options(autoaim_demo PRIVATE -Wall -Wextra -Werror)
target_link_libraries(autoaim_demo PRIVATE Threads::Threads)
