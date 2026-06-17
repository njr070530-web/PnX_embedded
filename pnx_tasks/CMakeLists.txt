cmake_minimum_required(VERSION 3.22)

if(NOT DEFINED PNX_CONFIGS_DIR)
    set(PNX_CONFIGS_DIR ${CMAKE_SOURCE_DIR}/pnx_configs)
endif()

add_library(pnx_tasks STATIC
    src/application_bootstrap.cpp
    src/service_bootstrap.cpp
    src/task_bootstrap.cpp
    src/usb_message_registry.cpp
    src/test.cpp
    gimbal/src/gimbal_control_task.cpp
    gimbal/src/vision_tx_task.cpp
    wheel_legged/src/wheel_legged_task.cpp
    wheel_legged/src/wheel_legged_controller_inst.cpp
)

target_include_directories(pnx_tasks PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${PNX_CONFIGS_DIR}
)

target_include_directories(pnx_tasks PRIVATE
    ${CMAKE_SOURCE_DIR}/pnx_application/wheel_legged/src
)

target_link_libraries(pnx_tasks PUBLIC
    pnx_application
    pnx_modules
    pnx_usb
    pnx_devices
    pnx_os
)

target_compile_features(pnx_tasks PUBLIC cxx_std_17)
