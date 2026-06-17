cmake_minimum_required(VERSION 3.22)

if(NOT DEFINED PNX_CONFIGS_DIR)
    set(PNX_CONFIGS_DIR ${CMAKE_SOURCE_DIR}/pnx_configs)
endif()

set(OS_MSG_ENGINE_DIR ${CMAKE_CURRENT_SOURCE_DIR}/internal/msg_engine)

file(GLOB_RECURSE OS_MSG_ENGINE_SOURCES ${OS_MSG_ENGINE_DIR}/*.c)

set(OS_SOURCES
    ${CMAKE_CURRENT_SOURCE_DIR}/src/os_rtos_threadx.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/os_msg.cpp
    ${OS_MSG_ENGINE_SOURCES}
)

add_library(pnx_os STATIC ${OS_SOURCES})

target_include_directories(pnx_os
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/include
        ${PNX_CONFIGS_DIR}
    PRIVATE
        ${OS_MSG_ENGINE_DIR}
        ${OS_MSG_ENGINE_DIR}/app
        ${OS_MSG_ENGINE_DIR}/comp
        ${OS_MSG_ENGINE_DIR}/core
)

target_link_libraries(pnx_os PUBLIC pnx_platform)

target_compile_features(pnx_os PUBLIC cxx_std_17)
