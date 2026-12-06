# 只注册当前阶段需要的源码；后续模块接入时显式扩展清单。
set(hal_dir Drivers/STM32H7xx_HAL_Driver)
set(freertos_dir Middlewares/Third_Party/FreeRTOS/Source)
set(linker_script ${CMAKE_CURRENT_SOURCE_DIR}/STM32H750VBTX_FLASH.ld)

if(STM32_QSPI_BOOT)
    include(cmake/qspi_boot.cmake)
    return()
endif()

set(vendor_sources
    ${hal_dir}/Src/stm32h7xx_hal.c
    ${hal_dir}/Src/stm32h7xx_hal_cortex.c
    ${hal_dir}/Src/stm32h7xx_hal_gpio.c
    ${hal_dir}/Src/stm32h7xx_hal_rcc.c
    ${hal_dir}/Src/stm32h7xx_hal_rcc_ex.c
    ${hal_dir}/Src/stm32h7xx_hal_pwr.c
    ${hal_dir}/Src/stm32h7xx_hal_pwr_ex.c
    ${hal_dir}/Src/stm32h7xx_hal_flash.c
    ${hal_dir}/Src/stm32h7xx_hal_flash_ex.c
    ${hal_dir}/Src/stm32h7xx_hal_tim.c
    ${hal_dir}/Src/stm32h7xx_hal_tim_ex.c
    ${hal_dir}/Src/stm32h7xx_hal_dma.c
    ${hal_dir}/Src/stm32h7xx_hal_uart.c
    ${hal_dir}/Src/stm32h7xx_hal_uart_ex.c
    ${freertos_dir}/croutine.c
    ${freertos_dir}/event_groups.c
    ${freertos_dir}/list.c
    ${freertos_dir}/queue.c
    ${freertos_dir}/stream_buffer.c
    ${freertos_dir}/tasks.c
    ${freertos_dir}/timers.c
    ${freertos_dir}/CMSIS_RTOS_V2/cmsis_os2.c
    ${freertos_dir}/portable/GCC/ARM_CM4F/port.c
    ${freertos_dir}/portable/MemMang/heap_4.c
)

set(generated_core_sources
    Core/Src/main.c
    Core/Src/freertos.c
    Core/Src/gpio.c
    Core/Src/tim.c
    Core/Src/usart.c
    Core/Src/stm32h7xx_hal_msp.c
    Core/Src/stm32h7xx_hal_timebase_tim.c
    Core/Src/stm32h7xx_it.c
    Core/Src/syscalls.c
    Core/Src/sysmem.c
    Core/Src/system_stm32h7xx.c
)

add_executable(rescue.elf
    Core/Startup/startup_stm32h750vbtx.s
    ${generated_core_sources}
    ${vendor_sources}
    ${linker_script}
)

# Debug 预设保留核心任务代码调试体验，其余基础驱动/HAL/FreeRTOS 使用 -Os -g 控制内部 128 KB Flash 占用。
set_source_files_properties(${generated_core_sources} ${vendor_sources}
    TARGET_DIRECTORY rescue.elf
    PROPERTIES COMPILE_OPTIONS "$<$<CONFIG:Debug>:-Os>"
)

set_target_properties(rescue.elf PROPERTIES
    C_STANDARD 11
    C_STANDARD_REQUIRED YES
    LINK_DEPENDS ${linker_script}
)
target_include_directories(rescue.elf PRIVATE
    Core/Inc
    ${hal_dir}/Inc
    ${hal_dir}/Inc/Legacy
    Drivers/CMSIS/Device/ST/STM32H7xx/Include
    Drivers/CMSIS/Include
    ${freertos_dir}/include
    ${freertos_dir}/portable/GCC/ARM_CM4F
    ${freertos_dir}/CMSIS_RTOS_V2
)
target_compile_definitions(rescue.elf PRIVATE DEBUG USE_PWR_LDO_SUPPLY USE_HAL_DRIVER STM32H750xx)

# 沿用已验证的处理器、浮点 ABI 和各配置优化选项。
set(cpu_options -mcpu=cortex-m7 -mthumb -mthumb-interwork -mfpu=fpv5-d16 -mfloat-abi=hard)
target_compile_options(rescue.elf PRIVATE
    ${cpu_options}
    -ffunction-sections -fdata-sections -fno-common -fmessage-length=0
    $<$<COMPILE_LANGUAGE:ASM>:-x$<SEMICOLON>assembler-with-cpp>
    $<$<CONFIG:Debug>:-Og;-g>
    $<$<CONFIG:Release>:-Os>
    $<$<CONFIG:RelWithDebInfo>:-O2;-g>
    $<$<CONFIG:MinSizeRel>:-Os>
)
target_link_options(rescue.elf PRIVATE
    ${cpu_options}
    --specs=nano.specs
    -Wl,--gc-sections,--print-memory-usage,-Map=${PROJECT_BINARY_DIR}/rescue.map
    -T${linker_script}
)

if(STM32_RAM_APP)
    target_compile_definitions(rescue.elf PRIVATE RESCUE_VTOR_AT_VECTOR)
    target_link_options(rescue.elf BEFORE PRIVATE -Wl,--defsym=__rescue_app_in_sram=1)
endif()

add_subdirectory(App)

add_custom_command(TARGET rescue.elf POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -Oihex $<TARGET_FILE:rescue.elf> ${PROJECT_BINARY_DIR}/rescue.hex
    COMMAND ${CMAKE_OBJCOPY} -Obinary $<TARGET_FILE:rescue.elf> ${PROJECT_BINARY_DIR}/rescue.bin
    BYPRODUCTS ${PROJECT_BINARY_DIR}/rescue.hex ${PROJECT_BINARY_DIR}/rescue.bin
    COMMENT "生成 HEX 和 BIN 固件"
    VERBATIM
)

if(STM32_RAM_APP)
    find_package(Python3 REQUIRED COMPONENTS Interpreter)
    set(rescue_bin ${PROJECT_BINARY_DIR}/rescue.bin)
    set(qspi_image ${PROJECT_BINARY_DIR}/rescue.qspi.bin)
    set(pack_script ${PROJECT_SOURCE_DIR}/Boot/pack_image.py)
    add_custom_command(OUTPUT ${qspi_image}
        COMMAND ${Python3_EXECUTABLE} ${pack_script} ${rescue_bin} ${qspi_image}
        DEPENDS rescue.elf ${rescue_bin} ${pack_script}
        COMMENT "封装 QSPI 应用镜像"
        VERBATIM
    )
    add_custom_target(rescue-qspi ALL DEPENDS ${qspi_image})
endif()
