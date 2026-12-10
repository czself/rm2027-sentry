# =============================================================================
# @file tests/firmware/basic/uart_echo_demo/CMakeLists.txt
# @brief 最简串口收发示例固件的 CMake 配置
# @project RM2026
# @details 生成 test_uart_echo_demo 目标，用于验证 USART6 的收发链路。
# =============================================================================

project(uart_echo_demo)

include(${CMAKE_SOURCE_DIR}/cmake/TestFunctions.cmake)

create_embedded_test(${PROJECT_NAME}
    SOURCES
        main.c
    INCLUDE_DIRS
        ${CMAKE_CURRENT_SOURCE_DIR}
    LINK_LIBRARIES
        rm_components
        rm_platform_stm32f4
        rm_vendor_runtime
        rm_common
        rm_vendor_stm32_hal
)