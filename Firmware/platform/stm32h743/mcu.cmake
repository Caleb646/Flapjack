# STM32H743: one Cortex-M7, the same core and peripherals as the H747's CM7.
# Only the startup code, system file and device header are its own. The HAL glue,
# FreeRTOS hooks, syscalls, linker script and platform.c are the H747 CM7's, so a
# fix there reaches both MCUs.
set(H747_ROOT "${PLATFORM_ROOT}/stm32h747")
set(H747_CM7_ROOT "${H747_ROOT}/cm7")
set(H743_ROOT "${PLATFORM_ROOT}/stm32h743")

set(CMSIS_ROOT_DIR "${FLAPJACK_ROOT}/Vendor/STM32H7/CMSIS")
set(STM32_HAL_ROOT_DIR "${FLAPJACK_ROOT}/Vendor/STM32H7/STM32H7xx_HAL_Driver")
set(STM32_HAL_SRC_DIR "${STM32_HAL_ROOT_DIR}/Src")

set(PLATFORM_INCS
    "${CMSIS_ROOT_DIR}/Include"
    "${CMSIS_ROOT_DIR}/Device/ST/STM32H7xx/Include"
    "${STM32_HAL_ROOT_DIR}/Inc"
    ${PLATFORM_ROOT}
)

set(PLATFORM_SRCS
    ${STM32_HAL_SRC_DIR}/stm32h7xx_hal.c
    ${STM32_HAL_SRC_DIR}/stm32h7xx_hal_cortex.c
    ${STM32_HAL_SRC_DIR}/stm32h7xx_hal_gpio.c
    ${STM32_HAL_SRC_DIR}/stm32h7xx_hal_rcc.c
    ${STM32_HAL_SRC_DIR}/stm32h7xx_hal_rcc_ex.c
    ${STM32_HAL_SRC_DIR}/stm32h7xx_hal_pwr.c
    ${STM32_HAL_SRC_DIR}/stm32h7xx_hal_pwr_ex.c
    ${STM32_HAL_SRC_DIR}/stm32h7xx_hal_hsem.c
    ${STM32_HAL_SRC_DIR}/stm32h7xx_hal_uart.c
    ${STM32_HAL_SRC_DIR}/stm32h7xx_hal_uart_ex.c
    ${STM32_HAL_SRC_DIR}/stm32h7xx_hal_spi.c
    ${STM32_HAL_SRC_DIR}/stm32h7xx_hal_spi_ex.c
    ${STM32_HAL_SRC_DIR}/stm32h7xx_hal_i2c.c
    ${STM32_HAL_SRC_DIR}/stm32h7xx_hal_i2c_ex.c
    ${STM32_HAL_SRC_DIR}/stm32h7xx_hal_tim.c
    ${STM32_HAL_SRC_DIR}/stm32h7xx_hal_tim_ex.c
    ${STM32_HAL_SRC_DIR}/stm32h7xx_hal_dma.c
    ${STM32_HAL_SRC_DIR}/stm32h7xx_hal_dma_ex.c
    ${STM32_HAL_SRC_DIR}/stm32h7xx_hal_flash.c
    ${STM32_HAL_SRC_DIR}/stm32h7xx_hal_flash_ex.c
    ${STM32_HAL_SRC_DIR}/stm32h7xx_ll_spi.c
    "${H747_ROOT}/platform.c"
)

set(PLATFORM_DEFS
    USE_HAL_DRIVER
    USE_FULL_LL_DRIVER
    STM32H743xx
)

set(CM7_INCS "${H747_CM7_ROOT}/inc" "${FREERTOS_ROOT}/portable/GCC/ARM_CM7/r0p1")
set(CM7_SRCS
    "${H743_ROOT}/src/startup_stm32h743xx.s"
    "${H743_ROOT}/src/system_stm32h7xx_singlecore.c"
    "${H747_CM7_ROOT}/src/freertos.c"
    "${H747_CM7_ROOT}/src/stm32h7xx_hal_msp.c"
    "${H747_CM7_ROOT}/src/stm32h7xx_hal_timebase_tim.c"
    "${H747_CM7_ROOT}/src/stm32h7xx_it.c"
    "${H747_CM7_ROOT}/src/syscalls.c"
    "${H747_CM7_ROOT}/src/sysmem.c"
    "${FREERTOS_ROOT}/portable/GCC/ARM_CM7/r0p1/port.c"
    "${FREERTOS_ROOT}/portable/MemMang/heap_1.c"
)

add_executable(cm7 ${CM7_SRCS})
list(APPEND TARGETS cm7)

set(CM7_ARCH_OPTIONS
    -mcpu=cortex-m7
    -mthumb
    -mfpu=fpv5-sp-d16
    -mfloat-abi=hard
    -fdata-sections
    -ffunction-sections
    --specs=nosys.specs
    --specs=nano.specs
)

target_compile_options(cm7 PRIVATE -std=gnu11 ${CM7_ARCH_OPTIONS})
target_link_options(cm7 PRIVATE
    ${CM7_ARCH_OPTIONS}
    -static
    -T${H747_CM7_ROOT}/cm7_flash.ld
    -Wl,--gc-sections
    -Wl,--start-group -lc -lm -Wl,--end-group
    -Wl,-Map=${CMAKE_CURRENT_BINARY_DIR}/cm7.map
)
target_compile_definitions(cm7 PRIVATE CORE_CM7)
target_include_directories(cm7 SYSTEM PRIVATE ${CM7_INCS})
