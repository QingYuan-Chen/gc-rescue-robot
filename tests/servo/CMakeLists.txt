cmake_minimum_required(VERSION 3.20)
project(servo_check C)
enable_testing()

set(app_dir ../../firmware/stm32/App)
set(stubs_dir ../chassis/stubs)

add_executable(gimbal_switch_check
    test_gimbal_switch.c
    ${app_dir}/runtime/gimbal_switch.c)
target_include_directories(gimbal_switch_check PRIVATE ${stubs_dir} ${app_dir})
target_compile_features(gimbal_switch_check PRIVATE c_std_11)
target_compile_options(gimbal_switch_check PRIVATE -Wall -Wextra -Werror -UNDEBUG)
add_test(NAME gimbal_switch_check COMMAND gimbal_switch_check)
