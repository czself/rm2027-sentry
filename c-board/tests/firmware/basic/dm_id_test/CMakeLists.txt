# =============================================================================
# @file tests/firmware/basic/dm_id_test/CMakeLists.txt
# @brief DM 电机低速旋转 + 在线改 CAN ID 测试固件
# @details 通过 create_embedded_test() 生成 test_dm_id 目标，链接框架组件
#          （dmmotor 位于 rm_components_compat 中，由 rm_components 统一暴露）。
# =============================================================================

project(dm_id_test)

include(${CMAKE_SOURCE_DIR}/cmake/TestFunctions.cmake)

set(SOURCES main.c)

create_embedded_test(${PROJECT_NAME}
    SOURCES ${SOURCES}
    INCLUDE_DIRS
        ${CMAKE_CURRENT_SOURCE_DIR}
    LINK_LIBRARIES
        rm_components
        rm_platform_stm32f4
        rm_vendor_runtime
        rm_common
        rm_vendor_stm32_hal
)