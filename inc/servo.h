#ifndef INC_SERVO_H_
#define INC_SERVO_H_

#include <stdint.h>
#include <FreeRTOS.h>
#include "stm32f7xx_hal.h"
#include "stm32f7xx_hal_tim.h"

// everything here operates on pulse widths (us)
typedef struct {
	TIM_HandleTypeDef *timer;
	uint32_t channel;
	uint16_t min;
	uint16_t max;
	uint16_t pos;
} Servo;

uint8_t servo_angle(const volatile Servo *servo);
void servo_ease_to(
    volatile Servo *servo,
    uint8_t target_angle,
    uint64_t duration_ms,
    double (*easing_function)(double),
    TickType_t (*ticker)()
);
Servo servo_init(
    TIM_HandleTypeDef *timer,
    uint32_t channel,
    uint8_t min,
    uint8_t max
);
void servo_reset(volatile Servo *servo);
void servo_rotate(volatile Servo *servo, uint8_t angle);

#endif /* INC_SERVO_H_ */
