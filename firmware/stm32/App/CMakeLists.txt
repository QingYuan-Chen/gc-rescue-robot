set(app_sources
    robot_app.c
    bsp/board_outputs.c
    bsp/debug_uart.c
    bsp/gimbal_key.c
    bsp/servo.c
    bsp/imu.c
    bsp/mode_key.c
    bsp/vision_uart.c
    bsp/encoder.c
    bsp/motor.c
    bsp/qspi_flash.c
    bsp/soft_i2c.c
    bsp/ssd1306.c
    bsp/time_us.c
    control/chassis_kinematics.c
    control/heading_control.c
    control/wheel_speed.c
    debug/approach_commands.c
    debug/capture_commands.c
    debug/chassis_commands.c
    debug/deliver_commands.c
    debug/mission_commands.c
    debug/mission_log.c
    debug/motor_commands.c
    debug/speed_commands.c
    debug/vision_commands.c
    mission/approach_p0.c
    mission/capture_p1.c
    mission/capture_p1_guard.c
    mission/mission_common.c
    mission/mission_deliver.c
    mission/mission_deliver_align.c
    mission/mission_deliver_push.c
    mission/mission_deliver_search.c
    mission/mission_match.c
    mission/mission_match_scan.c
    mission/mission_opening.c
    mission/mission_opening_scan.c
    mission/mission_select.c
    perception/vision_geo.c
    perception/vision_obs.c
    protocol/vision_protocol.c
    runtime/chassis.c
    runtime/heading.c
    runtime/mode_ui.c
    runtime/motion_history.c
    runtime/wheel_io.c
    debug/debug_console.c
    runtime/runtime_monitor.c
)
target_sources(rescue.elf PRIVATE ${app_sources})
target_include_directories(rescue.elf PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})

# 严格检查新模块，不改变生成代码和第三方库的告警策略。
set_source_files_properties(${app_sources}
    TARGET_DIRECTORY rescue.elf
    PROPERTIES COMPILE_OPTIONS "-Wall;-Wextra;-Werror"
)

# 已验收的基础驱动、底层控制与 CLI 解析在 Debug 下采用 -Os -g，为任务状态机保留内部 Flash 余量。
set_property(SOURCE
    bsp/board_outputs.c bsp/debug_uart.c bsp/gimbal_key.c bsp/servo.c bsp/imu.c bsp/mode_key.c
    bsp/vision_uart.c bsp/encoder.c bsp/motor.c bsp/qspi_flash.c bsp/soft_i2c.c bsp/ssd1306.c bsp/time_us.c
    control/chassis_kinematics.c control/heading_control.c control/wheel_speed.c
    protocol/vision_protocol.c
    perception/vision_geo.c perception/vision_obs.c
    mission/approach_p0.c mission/capture_p1.c mission/capture_p1_guard.c mission/mission_common.c
    mission/mission_deliver.c mission/mission_deliver_align.c mission/mission_deliver_push.c mission/mission_deliver_search.c
    mission/mission_opening.c mission/mission_opening_scan.c mission/mission_select.c
    runtime/chassis.c runtime/heading.c runtime/mode_ui.c runtime/wheel_io.c runtime/motion_history.c runtime/runtime_monitor.c
    debug/approach_commands.c debug/capture_commands.c debug/chassis_commands.c debug/deliver_commands.c
    debug/mission_commands.c debug/mission_log.c debug/motor_commands.c debug/speed_commands.c debug/vision_commands.c debug/debug_console.c
    TARGET_DIRECTORY rescue.elf APPEND PROPERTY COMPILE_OPTIONS "$<$<CONFIG:Debug>:-Os>")

# 有限数校验必须在 Release 中保留 IEEE 浮点语义。
set_property(SOURCE control/chassis_kinematics.c control/heading_control.c control/wheel_speed.c perception/vision_geo.c runtime/wheel_io.c runtime/chassis.c runtime/motion_history.c mission/approach_p0.c mission/capture_p1.c mission/capture_p1_guard.c mission/mission_common.c mission/mission_deliver.c mission/mission_deliver_align.c mission/mission_deliver_push.c mission/mission_deliver_search.c mission/mission_match.c mission/mission_match_scan.c mission/mission_opening.c mission/mission_opening_scan.c mission/mission_select.c debug/approach_commands.c debug/capture_commands.c debug/chassis_commands.c debug/deliver_commands.c debug/mission_commands.c debug/speed_commands.c
    TARGET_DIRECTORY rescue.elf APPEND PROPERTY COMPILE_OPTIONS -fno-fast-math)
