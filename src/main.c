#include <FreeRTOS.h>

#include "main.h"

#include <stdio.h>

#include "adc.h"
#include "cmsis_os2.h"
#include "clock.h"
#include "dma.h"
#include "easing.h"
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
ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;

volatile Servo pan;
volatile Servo tilt;
volatile LdrQuad ldrquad;
volatile Scanner scanner;

osThreadId_t defaultTaskHandle;
const osThreadAttr_t default_task_attributes = {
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

osThreadId_t blueLedTaskHandle;
const osThreadAttr_t blue_led_task_attributes = {
    .name = "blueLedTask",
    .stack_size = 256 * 4,
    .priority = (osPriority_t) osPriorityNormal1,
};

osThreadId_t blueBtnTaskHandle;
const osThreadAttr_t blue_btn_task_attributes = {
    .name = "blueBtnTask",
    .stack_size = 256 * 4,
    .priority = (osPriority_t) osPriorityNormal3,
};

osThreadId_t scanner_task_handle;
const osThreadAttr_t scanner_task_attributes = {
    .name = "scanner_task",
    .stack_size = 256 * 4,
    .priority = (osPriority_t) osPriorityNormal2,
};

// prototypes
void start_default_task(void *argument);
void start_blue_led_task(void *argument);
void blue_btn_task(void *argument);
void blue_led_toggle(void);
void green_led_toggle(void);
void red_led_toggle(void);
void scanner_task(void *argument);
void scanner_init_task(void *argument);
TickType_t ticks_to_ms(void);

int main(void) {
    mpu_config();
    HAL_Init();
    sysclock_init(Error_Handler);
    gpio_init();
    dma_init();
    tim3_init(&htim3, Error_Handler);
    uart_init(&huart3, Error_Handler);

    uartTxMutex = xSemaphoreCreateMutex();
    pan = servo_init(&htim3, TIM_CHANNEL_1, 0, 180);
    tilt = servo_init(&htim3, TIM_CHANNEL_2, 90, 180);
    osKernelInitialize();

    defaultTaskHandle = osThreadNew(start_default_task, NULL, &default_task_attributes);
    blueLedTaskHandle = osThreadNew(start_blue_led_task, NULL, &blue_led_task_attributes);
    scanner_init_task_handle = osThreadNew(scanner_init_task, NULL, &scanner_init_task_attributes);
    blueBtnTaskHandle = osThreadNew(blue_btn_task, NULL, &blue_btn_task_attributes);
    scanner_task_handle = osThreadNew(scanner_task, NULL, &scanner_task_attributes);

    printf("start scheduler...\r\n");
    osKernelStart();
    while (1) { }
}

void scanner_init_task(void *argument) {
    adc_init(&hadc1, Error_Handler);
    ldrquad = (LdrQuad) { .adc = &hadc1, .buffer = {0} };
    scanner = scanner_init(&ldrquad, &pan, &tilt, ticks_to_ms);
    // TODO i think this will kick off an ADC conversion, so might want to move into scanner
    ldrquad_start_dma(scanner.ldrquad);
    vTaskDelete(NULL);
}

void blue_btn_task(void *argument) {
    static uint32_t notification;
    while (1) {
        notification = ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        if (notification) {
            servo_ease_to(scanner.pan, 120, 200, cubic, scanner.ticker);
            // if (scanner.state == BUSY) {
            //     scanner_cancel(&scanner);
            // } else {
            //     scanner_start(&scanner);
            // }
        }
    }
}

void blue_led_toggle(void) {
    //printf("%lu\r\n", ticks_to_ms());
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

            switch (scanner.state) {
                case BUSY:
                    vTaskDelay(500 / portTICK_PERIOD_MS);
                    scanner_step(&scanner);
                    break;
                case DONE:
                    printf("min: %d, max: %d\r\n", scanner.result.min, scanner.result.max);
                    // servo_rotate(scanner.pan, scanner.result.max_pos.pan);
                    // servo_rotate(scanner.tilt, scanner.result.max_pos.tilt);
                    break;
                default:
                    break;
            }
        }
    }
}

void start_default_task(void *argument) {
    while (1) {
        osDelay(1);
    }
}

void start_blue_led_task(void *argument) {
    while (1) {
        blue_led_toggle();
        osDelay(pdTICKS_TO_MS(750));
    }
}

TickType_t ticks_to_ms(void) {
    return pdTICKS_TO_MS(xTaskGetTickCount());
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef* hadc) {
    if (hadc == &hadc1) {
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
    red_led_toggle();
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
