#include <FreeRTOS.h>

#include "main.h"
#include "cmsis_os2.h"
#include "clock.h"
#include "dma.h"
#include "gpio.h"
#include "mpu.h"
#include "timer.h"
#include "uart.h"
#include "semphr.h"
#include "servo.h"

// vars
TIM_HandleTypeDef htim3;
SemaphoreHandle_t uartTxMutex;
UART_HandleTypeDef huart3;
DMA_HandleTypeDef hdma_adc1;
ADC_HandleTypeDef hadc1;
volatile Servo pan;
volatile Servo tilt;

osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};

osThreadId_t blueLedTaskHandle;
const osThreadAttr_t blueLedTask_attributes = {
    .name = "blueLedTask",
    .stack_size = 256 * 4,
    .priority = (osPriority_t) osPriorityNormal1,
  };

// prototypes
void StartDefaultTask(void *argument);
void StartBlueLedTask(void *argument);
void blue_led_toggle(void);

int main(void) {
    mpu_config();
    HAL_Init();
    sysclock_init(Error_Handler);
    gpio_init();
    dma_init();
    tim3_init(Error_Handler);
    uart_init(Error_Handler);

    uartTxMutex = xSemaphoreCreateMutex();
    osKernelInitialize();

    defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);
    blueLedTaskHandle = osThreadNew(StartBlueLedTask, NULL, &blueLedTask_attributes);

    osKernelStart();
    while (1) { }
}

void StartDefaultTask(void *argument) {
    while (1) {
        osDelay(1);
    }
}

void StartBlueLedTask(void *argument) {
    while (1) {
        blue_led_toggle();
        osDelay(750);
    }
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
    if (htim->Instance == TIM6) {
        HAL_IncTick();
    }
}

void blue_led_toggle(void) {
    HAL_GPIO_TogglePin(GPIOB, LD2_Pin);
}

void Error_Handler(void) {
    __disable_irq();
    while (1) { }
}

// TODO
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line) {
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
