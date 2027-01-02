cmake_minimum_required(VERSION 3.16)

project(rm2026_host_unit_tests C CXX)

enable_testing()

add_executable(test_camera_pitch
    camera_pitch_test.c
    ../firmware/basic/camera_pitch_gimbal/camera_pitch.c
)
target_include_directories(test_camera_pitch PRIVATE ../firmware/basic/camera_pitch_gimbal)
target_compile_features(test_camera_pitch PRIVATE c_std_11)
target_compile_options(test_camera_pitch PRIVATE -Wall -Wextra -Wpedantic -Werror)
target_link_libraries(test_camera_pitch PRIVATE m)
add_test(NAME camera_pitch COMMAND test_camera_pitch)

add_executable(test_camera_pitch_recovery
    camera_pitch_recovery_test.c
    ../firmware/basic/camera_pitch_gimbal/pitch_recovery.c
    ../firmware/basic/camera_pitch_gimbal/pitch_output_policy.c
)
target_include_directories(test_camera_pitch_recovery PRIVATE
    ../firmware/basic/camera_pitch_gimbal)
target_compile_features(test_camera_pitch_recovery PRIVATE c_std_11)
target_compile_options(test_camera_pitch_recovery PRIVATE
    -Wall -Wextra -Wpedantic -Werror)
target_link_libraries(test_camera_pitch_recovery PRIVATE m)
add_test(NAME camera_pitch_recovery COMMAND test_camera_pitch_recovery)

add_executable(test_pitch_output_policy
    pitch_output_policy_test.c
    ../firmware/basic/camera_pitch_gimbal/pitch_output_policy.c
)
target_include_directories(test_pitch_output_policy PRIVATE
    ../firmware/basic/camera_pitch_gimbal)
target_compile_features(test_pitch_output_policy PRIVATE c_std_11)
target_compile_options(test_pitch_output_policy PRIVATE
    -Wall -Wextra -Wpedantic -Werror)
target_link_libraries(test_pitch_output_policy PRIVATE m)
add_test(NAME pitch_output_policy COMMAND test_pitch_output_policy)

add_library(rm_safety_host STATIC
    ../../components/services/safety/safety_manager.c
)
target_include_directories(rm_safety_host PUBLIC
    ../../components/services/safety
)
target_compile_features(rm_safety_host PUBLIC c_std_11)
target_compile_options(rm_safety_host PRIVATE
    -Wall
    -Wextra
    -Wpedantic
    -Werror
)

add_executable(test_safety_manager
    safety_manager_test.c
)
target_link_libraries(test_safety_manager PRIVATE rm_safety_host)
target_compile_features(test_safety_manager PRIVATE c_std_11)
target_compile_options(test_safety_manager PRIVATE
    -Wall
    -Wextra
    -Wpedantic
    -Werror
)

add_test(NAME safety_manager COMMAND test_safety_manager)

add_executable(test_remote_control_adapter
    remote_control_adapter_test.cpp
)
target_include_directories(test_remote_control_adapter PRIVATE
    ../../components/devices/remote
)
target_compile_features(test_remote_control_adapter PRIVATE cxx_std_14)
target_compile_options(test_remote_control_adapter PRIVATE
    -Wall
    -Wextra
    -Wpedantic
    -Werror
)
add_test(NAME remote_control_adapter COMMAND test_remote_control_adapter)

add_library(rm_et08_profile_host STATIC
    ../../applications/robot/command/et08_input_profile.cpp
)
target_include_directories(rm_et08_profile_host PUBLIC
    ../../applications/robot/command
    ../../applications/robot/include
    ../../applications/robot/referee
    ../../components/devices/remote
    ../../components/devices/remote/et08
)
target_compile_features(rm_et08_profile_host PUBLIC cxx_std_14)
target_compile_options(rm_et08_profile_host PRIVATE
    -Wall
    -Wextra
    -Wpedantic
    -Werror
)

add_executable(test_et08_input_profile
    et08_input_profile_test.cpp
)
target_link_libraries(test_et08_input_profile PRIVATE
    rm_et08_profile_host
    rm_safety_host
)
target_compile_features(test_et08_input_profile PRIVATE cxx_std_14)
target_compile_options(test_et08_input_profile PRIVATE
    -Wall
    -Wextra
    -Wpedantic
    -Werror
)
add_test(NAME et08_input_profile
         COMMAND test_et08_input_profile)

add_library(rm_gimbal_limits_host STATIC
    ../../applications/robot/gimbal/gimbal_limits.c
)
target_include_directories(rm_gimbal_limits_host PUBLIC
    ../../applications/robot/gimbal
)
target_compile_features(rm_gimbal_limits_host PUBLIC c_std_11)
target_compile_options(rm_gimbal_limits_host PRIVATE
    -Wall
    -Wextra
    -Wpedantic
    -Werror
)

add_executable(test_gimbal_limits
    gimbal_limits_test.c
)
target_link_libraries(test_gimbal_limits PRIVATE
    rm_gimbal_limits_host
)
target_compile_features(test_gimbal_limits PRIVATE c_std_11)
target_compile_options(test_gimbal_limits PRIVATE
    -Wall
    -Wextra
    -Wpedantic
    -Werror
)
add_test(NAME gimbal_limits COMMAND test_gimbal_limits)

add_library(rm_gimbal_axis_state_host STATIC
    ../../applications/robot/gimbal/gimbal_axis_state.c
)
target_include_directories(rm_gimbal_axis_state_host PUBLIC
    ../../applications/robot/gimbal
    ../../applications/robot/include
    ../../applications/robot/referee
)
target_compile_features(rm_gimbal_axis_state_host PUBLIC c_std_11)
target_compile_options(rm_gimbal_axis_state_host PRIVATE
    -Wall
    -Wextra
    -Wpedantic
    -Werror
)

add_executable(test_gimbal_axis_state
    gimbal_axis_state_test.c
)
target_link_libraries(test_gimbal_axis_state PRIVATE
    rm_gimbal_axis_state_host
    m
)
target_compile_features(test_gimbal_axis_state PRIVATE c_std_11)
target_compile_options(test_gimbal_axis_state PRIVATE
    -Wall
    -Wextra
    -Wpedantic
    -Werror
)
add_test(NAME gimbal_axis_state
         COMMAND test_gimbal_axis_state)

add_executable(test_gimbal_units
    gimbal_units_test.c
)
target_include_directories(test_gimbal_units PRIVATE
    ../../applications/robot/gimbal
)
target_compile_features(test_gimbal_units PRIVATE c_std_11)
target_compile_options(test_gimbal_units PRIVATE
    -Wall
    -Wextra
    -Wpedantic
    -Werror
)
target_link_libraries(test_gimbal_units PRIVATE m)
add_test(NAME gimbal_units COMMAND test_gimbal_units)

add_executable(test_deliver_config
    deliver_config_test.c
)
target_include_directories(test_deliver_config PRIVATE
    stubs
    ../../applications/robot/config
)
target_compile_features(test_deliver_config PRIVATE c_std_11)
target_compile_options(test_deliver_config PRIVATE
    -Wall
    -Wextra
    -Wpedantic
    -Werror
)
target_link_libraries(test_deliver_config PRIVATE m)
add_test(NAME deliver_config COMMAND test_deliver_config)

# Exercise the profile-specific branch as well as the default infantry config.
add_executable(test_sentinel_deliver_config deliver_config_test.c)
target_include_directories(test_sentinel_deliver_config PRIVATE
    $<TARGET_PROPERTY:test_deliver_config,INCLUDE_DIRECTORIES>)
target_compile_definitions(test_sentinel_deliver_config PRIVATE
    ROBOT_PROFILE_INFANTRY=0 ROBOT_PROFILE_SENTINEL=1)
target_compile_features(test_sentinel_deliver_config PRIVATE c_std_11)
target_compile_options(test_sentinel_deliver_config PRIVATE
    -Wall -Wextra -Wpedantic -Werror)
target_link_libraries(test_sentinel_deliver_config PRIVATE m)
add_test(NAME sentinel_deliver_config COMMAND test_sentinel_deliver_config)

add_executable(test_deliver_init
    deliver_init_test.c
    ../../applications/robot/deliver/deliver.c
    ../../applications/robot/deliver/deliver_trigger.c
)
target_include_directories(test_deliver_init PRIVATE
    stubs/deliver
    stubs/referee
    stubs
    ../../applications/robot/config
    ../../applications/robot/deliver
    ../../applications/robot/diagnostics
    ../../applications/robot/gimbal
    ../../applications/robot/include
    ../../applications/robot/referee
    ../../components/algorithms/pid
    ../../components/devices/motor
    ../../components/devices/motor/dji
    ../../components/services/device_health
    ../../platform/stm32f4/can
    ../../platform/stm32f4/time
)
target_compile_definitions(test_deliver_init PRIVATE
    ROBOT_PROFILE_INFANTRY=0 ROBOT_PROFILE_SENTINEL=1)
target_compile_features(test_deliver_init PRIVATE c_std_11)
# Exercise the real initializer without linking the unused runtime hardware paths.
target_compile_options(test_deliver_init PRIVATE
    -Wall -Wextra -Wpedantic -Werror -ffunction-sections -fdata-sections)
target_link_options(test_deliver_init PRIVATE -Wl,--gc-sections)
target_link_libraries(test_deliver_init PRIVATE m)
add_test(NAME deliver_init COMMAND test_deliver_init)

# Same production command path as the initializer test, now exercising runtime.
add_executable(test_deliver_phase
    deliver_phase_test.c
    ../../applications/robot/deliver/deliver.c
    ../../applications/robot/deliver/deliver_trigger.c
)
target_include_directories(test_deliver_phase PRIVATE
    $<TARGET_PROPERTY:test_deliver_init,INCLUDE_DIRECTORIES>)
target_compile_definitions(test_deliver_phase PRIVATE
    ROBOT_PROFILE_INFANTRY=0 ROBOT_PROFILE_SENTINEL=1)
target_compile_features(test_deliver_phase PRIVATE c_std_11)
target_compile_options(test_deliver_phase PRIVATE
    -Wall -Wextra -Wpedantic -Werror -ffunction-sections -fdata-sections)
target_link_options(test_deliver_phase PRIVATE -Wl,--gc-sections)
target_link_libraries(test_deliver_phase PRIVATE m)
add_test(NAME deliver_phase COMMAND test_deliver_phase)

add_library(rm_deliver_trigger_host STATIC
    ../../applications/robot/deliver/deliver_trigger.c
)
target_include_directories(rm_deliver_trigger_host PUBLIC
    ../../applications/robot/deliver
)
target_compile_features(rm_deliver_trigger_host PUBLIC c_std_11)
target_compile_options(rm_deliver_trigger_host PRIVATE
    -Wall
    -Wextra
    -Wpedantic
    -Werror
)

add_executable(test_deliver_trigger
    deliver_trigger_test.c
)
target_link_libraries(test_deliver_trigger PRIVATE
    rm_deliver_trigger_host
)
target_compile_features(test_deliver_trigger PRIVATE c_std_11)
target_compile_options(test_deliver_trigger PRIVATE
    -Wall
    -Wextra
    -Wpedantic
    -Werror
)
add_test(NAME deliver_trigger COMMAND test_deliver_trigger)

add_library(rm_chassis_kinematics_host STATIC
    ../../applications/robot/chassis/chassis_follow.c
    ../../applications/robot/chassis/chassis_kinematics.c
)
target_include_directories(rm_chassis_kinematics_host PUBLIC
    ../../applications/robot/chassis
)
target_compile_features(rm_chassis_kinematics_host PUBLIC c_std_11)
target_compile_options(rm_chassis_kinematics_host PRIVATE
    -Wall
    -Wextra
    -Wpedantic
    -Werror
)

add_executable(test_chassis_kinematics
    chassis_kinematics_test.c
)
target_link_libraries(test_chassis_kinematics PRIVATE
    rm_chassis_kinematics_host
    m
)
target_compile_features(test_chassis_kinematics PRIVATE c_std_11)
target_compile_options(test_chassis_kinematics PRIVATE
    -Wall
    -Wextra
    -Wpedantic
    -Werror
)
add_test(NAME chassis_kinematics
         COMMAND test_chassis_kinematics)

add_library(rm_device_health_host STATIC
    ../../components/services/device_health/daemon.c
)
target_include_directories(rm_device_health_host PUBLIC
    ../../components/services/device_health
    ../../platform/stm32f4/time
)
target_compile_features(rm_device_health_host PUBLIC c_std_11)
target_compile_options(rm_device_health_host PRIVATE
    -Wall
    -Wextra
    -Wpedantic
    -Werror
)

add_executable(test_device_health
    device_health_test.c
)
target_link_libraries(test_device_health PRIVATE rm_device_health_host)
target_compile_features(test_device_health PRIVATE c_std_11)
target_compile_options(test_device_health PRIVATE
    -Wall
    -Wextra
    -Wpedantic
    -Werror
)

add_test(NAME device_health COMMAND test_device_health)

add_library(rm_format_host STATIC
    ../../platform/stm32f4/utils/utils.c
)
target_include_directories(rm_format_host PUBLIC
    ../../platform/stm32f4/utils
)
target_compile_features(rm_format_host PUBLIC c_std_11)
target_compile_options(rm_format_host PRIVATE
    -Wall
    -Wextra
    -Wpedantic
    -Werror
)

add_executable(test_format
    format_test.c
)
target_link_libraries(test_format PRIVATE rm_format_host m)
target_compile_features(test_format PRIVATE c_std_11)
target_compile_options(test_format PRIVATE
    -Wall
    -Wextra
    -Wpedantic
    -Werror
)

add_test(NAME format COMMAND test_format)

add_library(rm_rx_queue_host STATIC
    ../../platform/common/transport/rm_rx_queue.c
)
target_include_directories(rm_rx_queue_host PUBLIC
    ../../platform/common/transport
)
target_compile_features(rm_rx_queue_host PUBLIC c_std_11)
target_compile_options(rm_rx_queue_host PRIVATE
    -Wall
    -Wextra
    -Wpedantic
    -Werror
)

add_executable(test_rx_queue
    rx_queue_test.c
)
target_link_libraries(test_rx_queue PRIVATE rm_rx_queue_host)
target_compile_features(test_rx_queue PRIVATE c_std_11)
target_compile_options(test_rx_queue PRIVATE
    -Wall
    -Wextra
    -Wpedantic
    -Werror
)

add_test(NAME rx_queue COMMAND test_rx_queue)

add_library(rm_pid_host STATIC
    ../../components/algorithms/pid/controller.c
)
target_include_directories(rm_pid_host PUBLIC
    stubs
    ../../components/algorithms/pid
)
target_compile_features(rm_pid_host PUBLIC c_std_11)
target_compile_options(rm_pid_host PRIVATE
    -Wall
    -Wextra
    -Wpedantic
    -Werror
)

add_executable(test_pid_reset
    pid_reset_test.c
)
target_link_libraries(test_pid_reset PRIVATE rm_pid_host m)
target_compile_features(test_pid_reset PRIVATE c_std_11)
target_compile_options(test_pid_reset PRIVATE
    -Wall
    -Wextra
    -Wpedantic
    -Werror
)

add_test(NAME pid_reset COMMAND test_pid_reset)

add_library(rm_vision_protocol_host STATIC
    ../../components/devices/vision/vision_protocol.c
)
target_include_directories(rm_vision_protocol_host PUBLIC
    ../../components/devices/vision
)
target_compile_features(rm_vision_protocol_host PUBLIC c_std_11)
target_compile_options(rm_vision_protocol_host PRIVATE
    -Wall
    -Wextra
    -Wpedantic
    -Werror
)

add_executable(test_vision_protocol
    vision_protocol_test.c
)
target_link_libraries(test_vision_protocol PRIVATE
    rm_vision_protocol_host
    m
)
target_compile_features(test_vision_protocol PRIVATE c_std_11)
target_compile_options(test_vision_protocol PRIVATE
    -Wall
    -Wextra
    -Wpedantic
    -Werror
)

add_test(NAME vision_protocol COMMAND test_vision_protocol)

add_library(rm_nav_command_core_host STATIC
    ../../applications/robot/command/nav_command_core.c
)
target_include_directories(rm_nav_command_core_host PUBLIC
    stubs
    ../../applications/robot/include
    ../../applications/robot/config
    ../../applications/robot/command
    ../../applications/robot/referee
    ../../components/devices/vision
)
target_compile_features(rm_nav_command_core_host PUBLIC c_std_11)
target_compile_options(rm_nav_command_core_host PRIVATE
    -Wall
    -Wextra
    -Wpedantic
    -Werror
)

add_executable(test_nav_command
    nav_command_test.c
)
target_link_libraries(test_nav_command PRIVATE
    rm_nav_command_core_host
    m
)
target_compile_features(test_nav_command PRIVATE c_std_11)
target_compile_options(test_nav_command PRIVATE
    -Wall
    -Wextra
    -Wpedantic
    -Werror
)
add_test(NAME nav_command COMMAND test_nav_command)

add_library(rm_vision_link_state_host STATIC
    ../../components/devices/vision/vision_link_state.c
)
target_include_directories(rm_vision_link_state_host PUBLIC
    ../../components/devices/vision
)
target_compile_features(rm_vision_link_state_host PUBLIC c_std_11)
target_compile_options(rm_vision_link_state_host PRIVATE
    -Wall
    -Wextra
    -Wpedantic
    -Werror
)

add_executable(test_vision_link_state
    vision_link_state_test.c
)
target_link_libraries(test_vision_link_state PRIVATE
    rm_vision_link_state_host
)
target_compile_features(test_vision_link_state PRIVATE c_std_11)
target_compile_options(test_vision_link_state PRIVATE
    -Wall
    -Wextra
    -Wpedantic
    -Werror
)

add_test(NAME vision_link_state COMMAND test_vision_link_state)

add_executable(test_vision_link_freshness
    vision_link_freshness_test.c
    ../../components/devices/vision/vision_link.c
)
target_include_directories(test_vision_link_freshness PRIVATE
    stubs/vision_link
    ../../platform/stm32f4/usart
)
target_link_libraries(test_vision_link_freshness PRIVATE
    rm_vision_link_state_host rm_vision_protocol_host rm_device_health_host m)
target_compile_features(test_vision_link_freshness PRIVATE c_std_11)
target_compile_options(test_vision_link_freshness PRIVATE -Wall -Wextra -Wpedantic -Werror)
add_test(NAME vision_link_freshness COMMAND test_vision_link_freshness)

add_executable(test_vision_align
    vision_align_test.c
)
target_include_directories(test_vision_align PRIVATE
    ../../applications/robot/gimbal
)
target_compile_features(test_vision_align PRIVATE c_std_11)
target_compile_options(test_vision_align PRIVATE
    -Wall
    -Wextra
    -Wpedantic
    -Werror
)
target_link_libraries(test_vision_align PRIVATE m)

add_test(NAME vision_align COMMAND test_vision_align)

add_library(rm_sentinel_target_policy_host STATIC
    ../../applications/robot/config/profiles/sentinel_target_policy.c
    ../../components/devices/vision/vision_protocol.c
)
target_include_directories(rm_sentinel_target_policy_host PUBLIC
    ../../applications/robot/config/profiles
    ../../components/devices/vision
)
target_compile_features(rm_sentinel_target_policy_host PUBLIC c_std_11)
target_compile_options(rm_sentinel_target_policy_host PRIVATE
    -Wall
    -Wextra
    -Wpedantic
    -Werror
)

add_executable(test_sentinel_target_policy
    sentinel_target_policy_test.c
)
target_link_libraries(test_sentinel_target_policy PRIVATE
    rm_sentinel_target_policy_host
    m
)
target_compile_features(test_sentinel_target_policy PRIVATE c_std_11)
target_compile_options(test_sentinel_target_policy PRIVATE
    -Wall
    -Wextra
    -Wpedantic
    -Werror
)

add_test(NAME sentinel_target_policy COMMAND test_sentinel_target_policy)

add_executable(test_tuning_telemetry_rx
    tuning_telemetry_rx_test.c
    ../../applications/robot/diagnostics/tuning_telemetry.c
)
target_include_directories(test_tuning_telemetry_rx PRIVATE
    ../../applications/robot/diagnostics)
target_compile_definitions(test_tuning_telemetry_rx PRIVATE TUNING_TELEMETRY_RX_ONLY)
target_compile_features(test_tuning_telemetry_rx PRIVATE c_std_11)
target_compile_options(test_tuning_telemetry_rx PRIVATE -Wall -Wextra -Wpedantic -Werror)
add_test(NAME tuning_telemetry_rx COMMAND test_tuning_telemetry_rx)

add_executable(test_ins_mount
    ins_mount_test.c
    ../../components/devices/imu/ins/ins_task.c
)
target_include_directories(test_ins_mount PRIVATE ../../components/devices/imu/ins)
# Exercise the firmware's matrix calculation with host libm in place of CMSIS-DSP.
target_compile_definitions(test_ins_mount PRIVATE
    INS_MOUNT_ONLY arm_sin_f32=sinf arm_cos_f32=cosf)
target_compile_features(test_ins_mount PRIVATE c_std_11)
target_compile_options(test_ins_mount PRIVATE -Wall -Wextra -Wpedantic -Werror)
target_link_libraries(test_ins_mount PRIVATE m)
add_test(NAME ins_mount COMMAND test_ins_mount)

add_executable(test_gimbal_lead
    gimbal_lead_test.c
)
target_include_directories(test_gimbal_lead PRIVATE ../../applications/robot/gimbal)
target_compile_features(test_gimbal_lead PRIVATE c_std_11)
target_compile_options(test_gimbal_lead PRIVATE -Wall -Wextra -Wpedantic -Werror)
target_link_libraries(test_gimbal_lead PRIVATE m)
add_test(NAME gimbal_lead COMMAND test_gimbal_lead)

add_executable(test_gimbal_antispin gimbal_antispin_test.c)
target_include_directories(test_gimbal_antispin PRIVATE ../../applications/robot/gimbal)
target_compile_features(test_gimbal_antispin PRIVATE c_std_11)
target_compile_options(test_gimbal_antispin PRIVATE -Wall -Wextra -Wpedantic -Werror)
target_link_libraries(test_gimbal_antispin PRIVATE m)
add_test(NAME gimbal_antispin COMMAND test_gimbal_antispin)

add_executable(test_sentinel_fire_auth
    sentinel_fire_auth_test.c
    ../../applications/robot/config/profiles/sentinel_deliver_auth.c
    ../../applications/robot/deliver/deliver_trigger.c
)
target_include_directories(test_sentinel_fire_auth PRIVATE
    stubs/referee
    ../../applications/robot/config
    ../../applications/robot/config/profiles
    ../../applications/robot/deliver
    ../../applications/robot/gimbal
)
target_compile_features(test_sentinel_fire_auth PRIVATE c_std_11)
target_compile_definitions(test_sentinel_fire_auth PRIVATE
    ROBOT_PROFILE_INFANTRY=0 ROBOT_PROFILE_SENTINEL=1)
target_compile_options(test_sentinel_fire_auth PRIVATE -Wall -Wextra -Wpedantic -Werror)
target_link_libraries(test_sentinel_fire_auth PRIVATE m)
add_test(NAME sentinel_fire_auth COMMAND test_sentinel_fire_auth)

add_executable(test_sentinel_gimbal_config sentinel_gimbal_config_test.c)
target_include_directories(test_sentinel_gimbal_config PRIVATE
    stubs/referee
    ../../applications/robot/config ../../applications/robot/gimbal)
target_compile_definitions(test_sentinel_gimbal_config PRIVATE
    ROBOT_PROFILE_INFANTRY=0 ROBOT_PROFILE_SENTINEL=1)
target_link_libraries(test_sentinel_gimbal_config PRIVATE rm_pid_host m)
target_compile_features(test_sentinel_gimbal_config PRIVATE c_std_11)
target_compile_options(test_sentinel_gimbal_config PRIVATE -Wall -Wextra -Wpedantic -Werror)
add_test(NAME sentinel_gimbal_config COMMAND test_sentinel_gimbal_config)

foreach(referee_enabled IN ITEMS 0 1)
    set(referee_test test_referee_freshness_${referee_enabled})
    add_executable(${referee_test}
        referee_freshness_test.c
        ../../applications/robot/referee/referee.c
        ../../applications/robot/config/profiles/sentinel_referee.c
        ../../components/devices/referee/rm_referee.c
        ../../components/devices/referee/crc_ref.c)
    target_include_directories(${referee_test} PRIVATE
        stubs/referee
        ../../applications/robot/config
        ../../applications/robot/config/profiles
        ../../applications/robot/referee
        ../../components/devices/referee
        ../../components/common
        ../../platform/boards/rm_f407/include
        ../../platform/stm32f4/usart)
    target_compile_definitions(${referee_test} PRIVATE
        ROBOT_PROFILE_INFANTRY=0 ROBOT_PROFILE_SENTINEL=1 REFEREE_ENABLE=${referee_enabled})
    target_compile_features(${referee_test} PRIVATE c_std_11)
    target_compile_options(${referee_test} PRIVATE -Wall -Wextra -Wpedantic -Werror)
    target_link_libraries(${referee_test} PRIVATE rm_device_health_host m)
    add_test(NAME referee_freshness_${referee_enabled} COMMAND ${referee_test})
endforeach()
