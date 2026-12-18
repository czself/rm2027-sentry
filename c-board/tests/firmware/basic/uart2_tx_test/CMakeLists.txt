include(${CMAKE_SOURCE_DIR}/cmake/TestFunctions.cmake)

create_embedded_test(uart2_tx_test
    SOURCES main.c diag_uart.c
    LINK_LIBRARIES
        rm_platform_stm32f4
        rm_vendor_runtime
        rm_common
        rm_vendor_stm32_hal
)

create_embedded_test(uart2_rtos
    SOURCES
        rtos.c diag_uart.c
        ${CMAKE_SOURCE_DIR}/firmware/rm_f407/freertos/rtos_hooks.c
    LINK_LIBRARIES
        rm_components_runtime
        rm_platform_stm32f4
        rm_vendor_runtime
        rm_vendor_stm32_hal
)

# Pull the board's static idle-task allocation hook from its archive before
# the FreeRTOS archive introduces its reference to the hook.
target_link_options(test_uart2_rtos PRIVATE -Wl,-u,vApplicationGetIdleTaskMemory)
