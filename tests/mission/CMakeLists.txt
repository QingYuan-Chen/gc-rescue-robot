cmake_minimum_required(VERSION 3.20)
project(mission_check C)
enable_testing()

set(app_dir ../../firmware/stm32/App)
set(stubs_dir ../chassis/stubs)

set(mission_deliver_sources
    ${app_dir}/mission/mission_deliver.c
    ${app_dir}/mission/mission_deliver_align.c
    ${app_dir}/mission/mission_deliver_push.c
    ${app_dir}/mission/mission_deliver_search.c)

set(mission_match_sources
    ${app_dir}/mission/mission_match.c
    ${app_dir}/mission/mission_match_scan.c)

add_executable(motion_history_check
    test_motion_history.c
    ${app_dir}/runtime/motion_history.c)
target_include_directories(motion_history_check PRIVATE ${stubs_dir} ${app_dir})
target_compile_features(motion_history_check PRIVATE c_std_11)
target_compile_options(motion_history_check PRIVATE -Wall -Wextra -Werror -UNDEBUG -fno-fast-math)
target_link_libraries(motion_history_check PRIVATE m)
add_test(NAME motion_history_check COMMAND motion_history_check)

add_executable(mission_common_check
    test_mission_common.c
    ${app_dir}/mission/mission_common.c
    ${app_dir}/mission/capture_p1_guard.c
    ${app_dir}/runtime/motion_history.c
    ${app_dir}/perception/vision_geo.c
    ${app_dir}/perception/vision_obs.c
    ${app_dir}/protocol/vision_protocol.c)
target_include_directories(mission_common_check PRIVATE ${stubs_dir} ${app_dir})
target_compile_features(mission_common_check PRIVATE c_std_11)
target_compile_options(mission_common_check PRIVATE -Wall -Wextra -Werror -UNDEBUG -fno-fast-math)
target_link_libraries(mission_common_check PRIVATE m)
add_test(NAME mission_common_check COMMAND mission_common_check)

add_executable(approach_p0_check
    test_approach_p0.c
    ${app_dir}/mission/approach_p0.c
    ${app_dir}/mission/mission_common.c
    ${app_dir}/mission/mission_select.c
    ${app_dir}/debug/approach_commands.c
    ${app_dir}/runtime/motion_history.c
    ${app_dir}/runtime/chassis.c
    ${app_dir}/control/chassis_kinematics.c
    ${app_dir}/control/heading_control.c
    ${app_dir}/perception/vision_geo.c
    ${app_dir}/perception/vision_obs.c
    ${app_dir}/protocol/vision_protocol.c)
target_include_directories(approach_p0_check PRIVATE ${stubs_dir} ${app_dir})
target_compile_features(approach_p0_check PRIVATE c_std_11)
target_compile_definitions(approach_p0_check PRIVATE _POSIX_C_SOURCE=200809L)
target_compile_options(approach_p0_check PRIVATE -Wall -Wextra -Werror -UNDEBUG -fno-fast-math)
target_link_libraries(approach_p0_check PRIVATE m)
add_test(NAME approach_p0_check COMMAND approach_p0_check)

add_executable(capture_p1_check
    test_capture_p1.c
    ${app_dir}/mission/capture_p1.c
    ${app_dir}/mission/capture_p1_guard.c
    ${app_dir}/mission/approach_p0.c
    ${app_dir}/mission/mission_common.c
    ${app_dir}/mission/mission_select.c
    ${mission_deliver_sources}
    ${app_dir}/debug/capture_commands.c
    ${app_dir}/debug/deliver_commands.c
    ${app_dir}/runtime/motion_history.c
    ${app_dir}/runtime/chassis.c
    ${app_dir}/control/chassis_kinematics.c
    ${app_dir}/control/heading_control.c
    ${app_dir}/perception/vision_geo.c
    ${app_dir}/perception/vision_obs.c
    ${app_dir}/protocol/vision_protocol.c)
target_include_directories(capture_p1_check PRIVATE ${stubs_dir} ${app_dir})
target_compile_features(capture_p1_check PRIVATE c_std_11)
target_compile_definitions(capture_p1_check PRIVATE _POSIX_C_SOURCE=200809L)
target_compile_options(capture_p1_check PRIVATE -Wall -Wextra -Werror -UNDEBUG -fno-fast-math)
target_link_libraries(capture_p1_check PRIVATE m)
add_test(NAME capture_p1_check COMMAND capture_p1_check)

add_executable(mission_deliver_check
    test_mission_deliver.c
    ${mission_deliver_sources}
    ${app_dir}/mission/capture_p1.c
    ${app_dir}/mission/capture_p1_guard.c
    ${app_dir}/mission/approach_p0.c
    ${app_dir}/mission/mission_common.c
    ${app_dir}/mission/mission_select.c
    ${app_dir}/debug/deliver_commands.c
    ${app_dir}/debug/capture_commands.c
    ${app_dir}/runtime/motion_history.c
    ${app_dir}/runtime/chassis.c
    ${app_dir}/control/chassis_kinematics.c
    ${app_dir}/control/heading_control.c
    ${app_dir}/perception/vision_geo.c
    ${app_dir}/perception/vision_obs.c
    ${app_dir}/protocol/vision_protocol.c)
target_include_directories(mission_deliver_check PRIVATE ${stubs_dir} ${app_dir})
target_compile_features(mission_deliver_check PRIVATE c_std_11)
target_compile_definitions(mission_deliver_check PRIVATE _POSIX_C_SOURCE=200809L)
target_compile_options(mission_deliver_check PRIVATE -Wall -Wextra -Werror -UNDEBUG -fno-fast-math)
target_link_libraries(mission_deliver_check PRIVATE m)
add_test(NAME mission_deliver_check COMMAND mission_deliver_check)

add_executable(mission_select_check
    test_mission_select.c
    ${app_dir}/mission/mission_select.c
    ${app_dir}/perception/vision_geo.c
    ${app_dir}/perception/vision_obs.c
    ${app_dir}/protocol/vision_protocol.c)
target_include_directories(mission_select_check PRIVATE ${stubs_dir} ${app_dir})
target_compile_features(mission_select_check PRIVATE c_std_11)
target_compile_options(mission_select_check PRIVATE -Wall -Wextra -Werror -UNDEBUG -fno-fast-math)
target_link_libraries(mission_select_check PRIVATE m)
add_test(NAME mission_select_check COMMAND mission_select_check)

add_executable(mission_opening_check
    test_mission_opening.c
    ${app_dir}/mission/mission_opening.c
    ${app_dir}/mission/mission_opening_scan.c
    ${mission_match_sources}
    ${app_dir}/mission/mission_common.c
    ${app_dir}/mission/mission_select.c
    ${mission_deliver_sources}
    ${app_dir}/mission/capture_p1.c
    ${app_dir}/mission/capture_p1_guard.c
    ${app_dir}/mission/approach_p0.c
    ${app_dir}/debug/mission_commands.c
    ${app_dir}/debug/deliver_commands.c
    ${app_dir}/debug/capture_commands.c
    ${app_dir}/runtime/motion_history.c
    ${app_dir}/runtime/chassis.c
    ${app_dir}/control/chassis_kinematics.c
    ${app_dir}/control/heading_control.c
    ${app_dir}/perception/vision_geo.c
    ${app_dir}/perception/vision_obs.c
    ${app_dir}/protocol/vision_protocol.c)
target_include_directories(mission_opening_check PRIVATE ${stubs_dir} ${app_dir})
target_compile_features(mission_opening_check PRIVATE c_std_11)
target_compile_definitions(mission_opening_check PRIVATE _POSIX_C_SOURCE=200809L)
target_compile_options(mission_opening_check PRIVATE -Wall -Wextra -Werror -UNDEBUG -fno-fast-math)
target_link_libraries(mission_opening_check PRIVATE m)
add_test(NAME mission_opening_check COMMAND mission_opening_check)

add_executable(mission_match_check
    test_mission_match.c
    ${mission_match_sources}
    ${app_dir}/mission/mission_opening.c
    ${app_dir}/mission/mission_opening_scan.c
    ${app_dir}/mission/mission_common.c
    ${app_dir}/mission/mission_select.c
    ${mission_deliver_sources}
    ${app_dir}/mission/capture_p1.c
    ${app_dir}/mission/capture_p1_guard.c
    ${app_dir}/mission/approach_p0.c
    ${app_dir}/debug/mission_commands.c
    ${app_dir}/debug/deliver_commands.c
    ${app_dir}/debug/capture_commands.c
    ${app_dir}/runtime/motion_history.c
    ${app_dir}/runtime/chassis.c
    ${app_dir}/control/chassis_kinematics.c
    ${app_dir}/control/heading_control.c
    ${app_dir}/perception/vision_geo.c
    ${app_dir}/perception/vision_obs.c
    ${app_dir}/protocol/vision_protocol.c)
target_include_directories(mission_match_check PRIVATE ${stubs_dir} ${app_dir})
target_compile_features(mission_match_check PRIVATE c_std_11)
target_compile_definitions(mission_match_check PRIVATE _POSIX_C_SOURCE=200809L)
target_compile_options(mission_match_check PRIVATE -Wall -Wextra -Werror -UNDEBUG -fno-fast-math)
target_link_libraries(mission_match_check PRIVATE m)
add_test(NAME mission_match_check COMMAND mission_match_check)

add_executable(mission_log_check
    test_mission_log.c
    ${app_dir}/debug/mission_log.c)
target_include_directories(mission_log_check PRIVATE ${stubs_dir} ${app_dir})
target_compile_features(mission_log_check PRIVATE c_std_11)
target_compile_definitions(mission_log_check PRIVATE _POSIX_C_SOURCE=200809L)
target_compile_options(mission_log_check PRIVATE -Wall -Wextra -Werror -UNDEBUG -fno-fast-math)
target_link_libraries(mission_log_check PRIVATE m)
add_test(NAME mission_log_check COMMAND mission_log_check)
