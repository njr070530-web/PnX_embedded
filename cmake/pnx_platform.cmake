# HAL / CMSIS / ThreadX / USBX 头文件与宏（供 pnx_os / pnx_bsp / pnx_usb 编译）

set(PNX_ROOT "${CMAKE_CURRENT_LIST_DIR}/..")

include(${CMAKE_CURRENT_LIST_DIR}/pnx_cmsis_dsp.cmake)

add_library(pnx_platform INTERFACE)

target_include_directories(pnx_platform INTERFACE
    ${PNX_ROOT}/Core/Inc
    ${PNX_ROOT}/AZURE_RTOS/App
    ${PNX_ROOT}/USBX/App
    ${PNX_ROOT}/USBX/Target
    ${PNX_ROOT}/Drivers/STM32H7xx_HAL_Driver/Inc
    ${PNX_ROOT}/Drivers/STM32H7xx_HAL_Driver/Inc/Legacy
    ${PNX_ROOT}/Drivers/CMSIS/Device/ST/STM32H7xx/Include
    ${PNX_ROOT}/Drivers/CMSIS/Include
    ${PNX_ROOT}/Middlewares/ST/threadx/common/inc
    ${PNX_ROOT}/Middlewares/ST/threadx/ports/cortex_m7/gnu/inc
    ${PNX_ROOT}/Middlewares/ST/usbx/common/core/inc
    ${PNX_ROOT}/Middlewares/ST/usbx/ports/generic/inc
    ${PNX_ROOT}/Middlewares/ST/usbx/common/usbx_stm32_device_controllers
    ${PNX_ROOT}/Middlewares/ST/usbx/common/usbx_device_classes/inc
)

target_link_libraries(pnx_platform INTERFACE pnx_cmsis_dsp)

target_compile_definitions(pnx_platform INTERFACE
    USE_PWR_LDO_SUPPLY
    USE_HAL_DRIVER
    STM32H723xx
    TX_INCLUDE_USER_DEFINE_FILE
    UX_INCLUDE_USER_DEFINE_FILE
)
