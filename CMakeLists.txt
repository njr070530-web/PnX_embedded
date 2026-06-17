cmake_minimum_required(VERSION 3.22)

#
# pnx_embedded 集成仓：CubeMX 平台 + 产品 submodule 链接固件
#

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

set(CMAKE_PROJECT_NAME pnx_embedded)
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

project(${CMAKE_PROJECT_NAME} LANGUAGES C CXX ASM)
message("Build type: " ${CMAKE_BUILD_TYPE})

include(${CMAKE_SOURCE_DIR}/cmake/pnx_platform.cmake)
include(${CMAKE_SOURCE_DIR}/cmake/pnx_product.cmake)

add_subdirectory(pnx_configs)
add_subdirectory(pnx_os)
add_subdirectory(pnx_libraries)
add_subdirectory(pnx_bsp)
add_subdirectory(pnx_devices)
add_subdirectory(pnx_modules)
add_subdirectory(pnx_application)
add_subdirectory(pnx_tasks)

add_custom_target(pnx_libs
    DEPENDS
        pnx_configs
        pnx_os
        pnx_libraries
        pnx_bsp
        pnx_devices
        pnx_modules
        pnx_usb
        pnx_application
        pnx_tasks
)

add_executable(${CMAKE_PROJECT_NAME})
add_subdirectory(cmake/stm32cubemx)

target_link_libraries(${CMAKE_PROJECT_NAME}
    -Wl,--start-group
    stm32cubemx
    pnx_tasks
    pnx_usb
    -Wl,--end-group
)

list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)
