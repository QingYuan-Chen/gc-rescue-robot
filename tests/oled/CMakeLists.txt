cmake_minimum_required(VERSION 3.20)
project(oled_check C)
enable_testing()

set(app_dir ../../firmware/stm32/App)
set(stubs_dir ../chassis/stubs)

add_executable(mode_ui_check
    test_mode_ui.c
    ${app_dir}/runtime/mode_ui.c
    ${app_dir}/bsp/ssd1306.c
    ${app_dir}/perception/vision_geo.c
    ${app_dir}/perception/vision_obs.c
    ${app_dir}/protocol/vision_protocol.c)
target_include_directories(mode_ui_check PRIVATE stubs ${stubs_dir} ${app_dir})
target_compile_features(mode_ui_check PRIVATE c_std_11)
target_compile_options(mode_ui_check PRIVATE -Wall -Wextra -Werror -UNDEBUG -fno-fast-math)
target_link_libraries(mode_ui_check PRIVATE m)
add_test(NAME mode_ui_check COMMAND mode_ui_check)
