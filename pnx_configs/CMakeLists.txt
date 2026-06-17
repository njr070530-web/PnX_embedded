cmake_minimum_required(VERSION 3.22)

add_library(pnx_configs INTERFACE)

target_include_directories(pnx_configs INTERFACE ${CMAKE_CURRENT_SOURCE_DIR})
