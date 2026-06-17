# CMSIS-DSP：根目录 DSP/ 预编译库与头文件

set(PNX_DSP_ROOT "${CMAKE_CURRENT_LIST_DIR}/../DSP")
set(PNX_CMSIS_DSP_LIB "${PNX_DSP_ROOT}/libCMSISDSP.a")

if(NOT EXISTS "${PNX_CMSIS_DSP_LIB}")
    message(FATAL_ERROR "CMSIS-DSP library not found: ${PNX_CMSIS_DSP_LIB}")
endif()

add_library(pnx_cmsis_dsp INTERFACE)

target_include_directories(pnx_cmsis_dsp INTERFACE
    ${PNX_DSP_ROOT}/Include
    ${PNX_DSP_ROOT}/Include/dsp
)

target_link_libraries(pnx_cmsis_dsp INTERFACE ${PNX_CMSIS_DSP_LIB})
