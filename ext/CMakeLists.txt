# cmsis6
add_library(cmsis6 INTERFACE)
target_include_directories(cmsis6 INTERFACE
        cmsis6/CMSIS/RTOS2/Include
        cmsis6/CMSIS/Core/Include
)

# freertos
set(FREERTOS_DIR "${CMAKE_CURRENT_SOURCE_DIR}/freertos")
add_library(freertos INTERFACE)
target_include_directories(freertos INTERFACE
        ${FREERTOS_DIR}/Source/include
        ${FREERTOS_DIR}/Source/portable/GCC/ARM_CM7/r0p1
        ${FREERTOS_DIR}/CMSIS/RTOS2/FreeRTOS/Include
)
target_sources(freertos PUBLIC
        ${FREERTOS_DIR}/Source/croutine.c
        ${FREERTOS_DIR}/Source/event_groups.c
        ${FREERTOS_DIR}/Source/list.c
        ${FREERTOS_DIR}/Source/queue.c
        ${FREERTOS_DIR}/Source/stream_buffer.c
        ${FREERTOS_DIR}/Source/tasks.c
        ${FREERTOS_DIR}/Source/timers.c
        ${FREERTOS_DIR}/Source/portable/MemMang/heap_4.c
        ${FREERTOS_DIR}/Source/portable/GCC/ARM_CM7/r0p1/port.c
)

# stm
add_library(stm INTERFACE)
target_include_directories(stm INTERFACE
        stm/Drivers/STM32F7xx_HAL_Driver/Inc
        stm/Drivers/STM32F7xx_HAL_Driver/Inc/Legacy
        stm/Drivers/CMSIS/Include
        stm/Drivers/CMSIS/Device/ST/STM32F7xx/Include
)
target_compile_definitions(stm INTERFACE
        USE_HAL_DRIVER  # not sure about this one
        STM32F767xx
)
target_sources(stm PUBLIC
        #stm/Drivers/CMSIS/Device/ST/STM32F7xx/Source/Templates/system_stm32f7xx.c
        stm/Drivers/STM32F7xx_HAL_Driver/Src/stm32f7xx_hal.c
        stm/Drivers/STM32F7xx_HAL_Driver/Src/stm32f7xx_hal_tim.c
        stm/Drivers/STM32F7xx_HAL_Driver/Src/stm32f7xx_hal_tim_ex.c
        stm/Drivers/STM32F7xx_HAL_Driver/Src/stm32f7xx_hal_cortex.c
        stm/Drivers/STM32F7xx_HAL_Driver/Src/stm32f7xx_hal_rcc.c
        stm/Drivers/STM32F7xx_HAL_Driver/Src/stm32f7xx_hal_rcc_ex.c
        stm/Drivers/STM32F7xx_HAL_Driver/Src/stm32f7xx_hal_flash.c
        stm/Drivers/STM32F7xx_HAL_Driver/Src/stm32f7xx_hal_flash_ex.c
        stm/Drivers/STM32F7xx_HAL_Driver/Src/stm32f7xx_hal_gpio.c
        stm/Drivers/STM32F7xx_HAL_Driver/Src/stm32f7xx_hal_dma.c
        stm/Drivers/STM32F7xx_HAL_Driver/Src/stm32f7xx_hal_pwr.c
        stm/Drivers/STM32F7xx_HAL_Driver/Src/stm32f7xx_hal_pwr_ex.c
        stm/Drivers/STM32F7xx_HAL_Driver/Src/stm32f7xx_hal_i2c.c
        stm/Drivers/STM32F7xx_HAL_Driver/Src/stm32f7xx_hal_i2c_ex.c
        stm/Drivers/STM32F7xx_HAL_Driver/Src/stm32f7xx_hal_exti.c
        stm/Drivers/STM32F7xx_HAL_Driver/Src/stm32f7xx_hal_uart.c
        stm/Drivers/STM32F7xx_HAL_Driver/Src/stm32f7xx_hal_uart_ex.c
        stm/Drivers/STM32F7xx_HAL_Driver/Src/stm32f7xx_hal_adc.c
        stm/Drivers/STM32F7xx_HAL_Driver/Src/stm32f7xx_hal_adc_ex.c
)

# unity
add_library(unity STATIC
        unity/src/unity.c
)
target_include_directories(unity PUBLIC
        unity/src
)