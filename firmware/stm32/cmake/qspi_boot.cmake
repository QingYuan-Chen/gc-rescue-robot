if(NOT STM32_QSPI_BOOT MATCHES "^(FLASH|RAM)$")
    message(FATAL_ERROR "STM32_QSPI_BOOT 只接受 FLASH 或 RAM")
endif()

add_executable(qspi_boot.elf
    Boot/qspi_boot.c
    Core/Startup/startup_stm32h750vbtx.s
    Core/Src/system_stm32h7xx.c
    Core/Src/syscalls.c
    Core/Src/sysmem.c
    App/bsp/board_outputs.c
    App/bsp/motor.c
    App/bsp/qspi_flash.c
    ${hal_dir}/Src/stm32h7xx_hal.c
    ${hal_dir}/Src/stm32h7xx_hal_cortex.c
    ${hal_dir}/Src/stm32h7xx_hal_gpio.c
    ${hal_dir}/Src/stm32h7xx_hal_rcc.c
    ${linker_script}
)
set_target_properties(qspi_boot.elf PROPERTIES
    C_STANDARD 11
    C_STANDARD_REQUIRED YES
    LINK_DEPENDS ${linker_script}
)
target_include_directories(qspi_boot.elf PRIVATE
    App Core/Inc
    ${hal_dir}/Inc
    ${hal_dir}/Inc/Legacy
    Drivers/CMSIS/Device/ST/STM32H7xx/Include
    Drivers/CMSIS/Include
)
target_compile_definitions(qspi_boot.elf PRIVATE
    USE_PWR_LDO_SUPPLY USE_HAL_DRIVER STM32H750xx RESCUE_VTOR_AT_VECTOR
)
set(boot_cpu -mcpu=cortex-m7 -mthumb -mfpu=fpv5-d16 -mfloat-abi=hard)
target_compile_options(qspi_boot.elf PRIVATE
    ${boot_cpu} -Os -g -ffunction-sections -fdata-sections -fno-common
)
set_source_files_properties(Boot/qspi_boot.c PROPERTIES COMPILE_OPTIONS "-Wall;-Wextra;-Werror")
target_link_options(qspi_boot.elf PRIVATE
    ${boot_cpu} --specs=nano.specs
    -Wl,--defsym=__rescue_boot_image=1
)
if(STM32_QSPI_BOOT STREQUAL "RAM")
    target_compile_definitions(qspi_boot.elf PRIVATE RESCUE_BOOT_SWD_STAGING)
    target_link_options(qspi_boot.elf PRIVATE -Wl,--defsym=__rescue_boot_in_sram=1)
endif()
target_link_options(qspi_boot.elf PRIVATE
    -Wl,--gc-sections,--print-memory-usage,-Map=${PROJECT_BINARY_DIR}/qspi_boot.map
    -T${linker_script}
)
add_custom_command(TARGET qspi_boot.elf POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -Obinary $<TARGET_FILE:qspi_boot.elf> ${PROJECT_BINARY_DIR}/qspi_boot.bin
    BYPRODUCTS ${PROJECT_BINARY_DIR}/qspi_boot.bin
    VERBATIM
)
