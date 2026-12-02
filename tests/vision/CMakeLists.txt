cmake_minimum_required(VERSION 3.20)
project(vision_check C)
enable_testing()

set(app_dir ../../firmware/stm32/App)
set(stubs_dir ../chassis/stubs)

add_executable(vision_protocol_check
    test_vision_protocol.c
    ${app_dir}/protocol/vision_protocol.c)
target_include_directories(vision_protocol_check PRIVATE ${app_dir})
target_compile_features(vision_protocol_check PRIVATE c_std_11)
target_compile_options(vision_protocol_check PRIVATE -Wall -Wextra -Werror -UNDEBUG)
add_test(NAME vision_protocol_check COMMAND vision_protocol_check)

add_executable(vision_obs_check
    test_vision_obs.c
    ${app_dir}/perception/vision_obs.c
    ${app_dir}/protocol/vision_protocol.c)
target_include_directories(vision_obs_check PRIVATE ${stubs_dir} ${app_dir})
target_compile_features(vision_obs_check PRIVATE c_std_11)
target_compile_options(vision_obs_check PRIVATE -Wall -Wextra -Werror -UNDEBUG)
add_test(NAME vision_obs_check COMMAND vision_obs_check)

add_executable(vision_geo_check
    test_vision_geo.c
    ${app_dir}/perception/vision_geo.c
    ${app_dir}/protocol/vision_protocol.c)
target_include_directories(vision_geo_check PRIVATE ${stubs_dir} ${app_dir})
target_compile_features(vision_geo_check PRIVATE c_std_11)
target_compile_options(vision_geo_check PRIVATE -Wall -Wextra -Werror -UNDEBUG -fno-fast-math)
target_link_libraries(vision_geo_check PRIVATE m)
add_test(NAME vision_geo_check COMMAND vision_geo_check)

add_executable(vision_commands_check
    test_vision_commands.c
    ${app_dir}/debug/vision_commands.c
    ${app_dir}/perception/vision_geo.c
    ${app_dir}/perception/vision_obs.c
    ${app_dir}/protocol/vision_protocol.c)
target_include_directories(vision_commands_check PRIVATE ${stubs_dir} ${app_dir})
target_compile_features(vision_commands_check PRIVATE c_std_11)
target_compile_definitions(vision_commands_check PRIVATE _POSIX_C_SOURCE=200809L)
target_compile_options(vision_commands_check PRIVATE -Wall -Wextra -Werror -UNDEBUG -fno-fast-math)
target_link_libraries(vision_commands_check PRIVATE m)
add_test(NAME vision_commands_check COMMAND vision_commands_check)
