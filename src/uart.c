#include "uart.h"

// extern UART_HandleTypeDef huart3;

void uart_init(UART_HandleTypeDef *huart3, void (*error_handler)(void)) {
    huart3->Instance = USART3;
    huart3->Init.BaudRate = 115200;
    huart3->Init.WordLength = UART_WORDLENGTH_8B;
    huart3->Init.StopBits = UART_STOPBITS_1;
    huart3->Init.Parity = UART_PARITY_NONE;
    huart3->Init.Mode = UART_MODE_TX_RX;
    huart3->Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart3->Init.OverSampling = UART_OVERSAMPLING_16;
    huart3->Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
    huart3->AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
    if (HAL_UART_Init(huart3) != HAL_OK) {
        error_handler();
    }
}