add_executable(app
        main.c
        adc.c
        clock.c
        dma.c
        easing.c
        gpio.c
        ldrquad.c
        mpu.c
        timer.c
        scanner.c
        servo.c
        uart.c
        cmsis_os2.c
        system_stm32f7xx.c
        stm32f7xx_it.c
        stm32f7xx_hal_msp.c
        stm32f7xx_hal_timebase_tim.c
        sysmem.c
        syscalls.c
        startup_stm32f767xx.s
)

target_link_libraries(app PUBLIC freertos)
target_link_libraries(app PUBLIC cmsis6)
target_link_libraries(app PUBLIC stm)
target_link_libraries(app PUBLIC utils_lib)
target_link_libraries(app PUBLIC m)


target_include_directories(app PUBLIC
        ../inc
)

add_compile_definitions(USE_NUCLEO_64 USE_HAL_DRIVER STM32F767xx)