#include <FreeRTOS.h>

#include "main.h"

#include <stdio.h>

#include "adc.h"
#include "cmsis_os2.h"
#include "clock.h"
#include "dma.h"
#include "gpio.h"
#include "mpu.h"
#include "timer.h"
#include "uart.h"
#include "semphr.h"
#include "servo.h"
#include "ldrquad.h"
#include "scanner.h"

// vars
TIM_HandleTypeDef htim3;
SemaphoreHandle_t uartTxMutex;
UART_HandleTypeDef huart3;
DMA_HandleTypeDef hdma_adc1;
ADC_HandleTypeDef hadc1;

volatile Servo pan;
volatile Servo tilt;
volatile LdrQuad ldrquad;
volatile Scanner scanner;

osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
    .name = "defaultTask",
    .stack_size = 256 * 4,
    .priority = (osPriority_t) osPriorityNormal,
};

osThreadId_t scanner_init_task_handle;
const osThreadAttr_t scanner_init_task_attributes = {
    .name = "scanner_init_task",
    .stack_size = 256 * 4,
    .priority = (osPriority_t) osPriorityHigh,
};

osThreadId_t blueBtnTaskHandle;
const osThreadAttr_t blueBtnTask_attributes = {
    .name = "blueBtnTask",
    .stack_size = 256 * 4,
    .priority = (osPriority_t) osPriorityNormal2,
};

osThreadId_t scanner_task_handle;
const osThreadAttr_t scanner_task_attributes = {
    .name = "scanner_task",
    .stack_size = 256 * 4,
    .priority = (osPriority_t) osPriorityNormal1,
};

// prototypes
void StartDefaultTask(void *argument);
void StartBlueLedTask(void *argument);
void blue_btn_task(void *argument);
void blue_led_toggle(void);
void green_led_toggle(void);
void red_led_toggle(void);
void scanner_task(void *argument);
void scanner_init_task(void *argument);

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
    scanner_init_task_handle = osThreadNew(scanner_init_task, NULL, &scanner_init_task_attributes);
    blueBtnTaskHandle = osThreadNew(blue_btn_task, NULL, &blueBtnTask_attributes);
    scanner_task_handle = osThreadNew(scanner_task, NULL, &scanner_task_attributes);

    printf("start scheduler...\r\n");
    osKernelStart();
    while (1) { }
}

void scanner_init_task(void *argument) {
    //blue_led_toggle();
    adc_init(Error_Handler);
    //vTaskDelay(1000 / portTICK_PERIOD_MS);
    ldrquad = (LdrQuad) { .adc = &hadc1, .buffer = {0} };
    scanner = scanner_init(&ldrquad, &pan, &tilt);
    // TODO i think this will kick off an ADC conversion, so might want to move into scanner
    ldrquad_start_dma(scanner.ldrquad);
    //red_led_toggle();
    vTaskDelete(NULL);
}

void blue_btn_task(void *argument) {
    static uint32_t notification;
    while (1) {
        notification = ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        if (notification) {
            //blue_led_toggle();
            if (scanner.state == BUSY) {
                scanner_cancel(&scanner);
            } else {
                scanner_start(&scanner);
            }
        }
    }
}

void blue_led_toggle(void) {
    HAL_GPIO_TogglePin(GPIOB, LD2_Pin);
}

void green_led_toggle(void) {
    HAL_GPIO_TogglePin(GPIOB, LD1_Pin);
}

void red_led_toggle(void) {
    HAL_GPIO_TogglePin(GPIOB, LD3_Pin);
}

// Called when an ADC conversion completes
void scanner_task(void *argument) {
    static uint32_t notification;

    while (1) {
        notification = ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        if (notification) {
            scanner_analyze(&scanner);

            //red_led_toggle();
            switch (scanner.state) {
                case BUSY:
                    vTaskDelay(500 / portTICK_PERIOD_MS);
                    scanner_step(&scanner);
                    break;
                case DONE:
                    printf("DONE\r\n");
                    printf("min: %d\r\n", scanner.result.min);
                    printf("max: %d\r\n", scanner.result.max);
                    // TODO need switch+led for light mode vs dark mode
                    // TODO move servos to position of min/max
                    break;
                default:
                    break;
            }
        }
    }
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

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef* hadc) {
    if (hadc == &hadc1) {
        //green_led_toggle();
        BaseType_t xHigherPriorityTaskWoken = pdFALSE;
        // Notify the thread so it will wake up when the ISR is complete
        vTaskNotifyGiveFromISR(scanner_task_handle, &xHigherPriorityTaskWoken);
        portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    }
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) {
    if (GPIO_Pin == USER_Btn_Pin) {
        BaseType_t xHigherPriorityTaskWoken = pdFALSE;
        // Notify the thread so it will wake up when the ISR is complete
        vTaskNotifyGiveFromISR(blueBtnTaskHandle, &xHigherPriorityTaskWoken);
        portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    }
}

int _write(int file, char* ptr, int len) {
    if (uartTxMutex) xSemaphoreTake(uartTxMutex, portMAX_DELAY);
    HAL_UART_Transmit(&huart3, (uint8_t*)ptr, len, HAL_MAX_DELAY);
    if (uartTxMutex) xSemaphoreGive(uartTxMutex);
    return len;
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
    if (htim->Instance == TIM6) {
        HAL_IncTick();
    }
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
