cmake_minimum_required(VERSION 3.22)

set(APPLICATION_SOURCES
    ${CMAKE_CURRENT_SOURCE_DIR}/wheel_legged/src/odometry.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/wheel_legged/src/lqr_controller.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/wheel_legged/src/vmc_solver.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/vision/src/vision_processor.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/vision/src/vision_tx_builder.cpp
)

add_library(pnx_application STATIC ${APPLICATION_SOURCES})

target_include_directories(pnx_application PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/gimbal/include
    ${CMAKE_CURRENT_SOURCE_DIR}/wheel_legged/include
    ${CMAKE_CURRENT_SOURCE_DIR}/vision/include
)

target_link_libraries(pnx_application PUBLIC pnx_devices pnx_libraries pnx_modules)

target_compile_features(pnx_application PUBLIC cxx_std_17)
