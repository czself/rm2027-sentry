include(${CMAKE_SOURCE_DIR}/cmake/TestFunctions.cmake)

option(CAMERA_PITCH_RECOVERY
    "Enable manual low-speed recovery from the nose-down mechanical stop" ON)

create_embedded_test(camera_pitch_gimbal
    SOURCES main.c camera_pitch.c pitch_recovery.c pitch_output_policy.c
    LINK_LIBRARIES rm_components_runtime rm_platform_stm32f4 rm_common rm_vendor_stm32_hal
)

if(CAMERA_PITCH_RECOVERY)
    target_compile_definitions(test_camera_pitch_gimbal PRIVATE PITCH_RECOVERY_ENABLE=1)
else()
    target_compile_definitions(test_camera_pitch_gimbal PRIVATE PITCH_RECOVERY_ENABLE=0)
endif()
