#ifndef PHOTON_SCAN_UART_H
#define PHOTON_SCAN_UART_H

#include "stm32f7xx_hal.h"
#include "stm32f7xx_hal_uart.h"

void uart_init(UART_HandleTypeDef *huart3, void (*error_handler)(void));

#endif //PHOTON_SCAN_UART_H