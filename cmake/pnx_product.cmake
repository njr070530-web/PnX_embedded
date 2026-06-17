# 产品层 submodule 路径（由 pnx_embedded 集成仓 include）

set(PNX_CONFIGS_DIR "${CMAKE_SOURCE_DIR}/pnx_configs" CACHE PATH "板级配置头文件目录")

set(PNX_PRODUCT_REPOS
    pnx_configs
    pnx_os
    pnx_libraries
    pnx_bsp
    pnx_devices
    pnx_modules
    pnx_application
    pnx_tasks
)

foreach(_pnx_repo IN LISTS PNX_PRODUCT_REPOS)
    if(NOT EXISTS "${CMAKE_SOURCE_DIR}/${_pnx_repo}/CMakeLists.txt")
        message(FATAL_ERROR
            "缺少产品模块 ${_pnx_repo}/ 。若使用 submodule：\n"
            "  git submodule update --init --recursive")
    endif()
endforeach()
