#include "servo.h"

#include <stdbool.h>
#include <stdio.h>

#include "utils.h"

#define MIN_ANGLE 0
#define MAX_ANGLE 180
#define MIN_PULSE 500
#define MAX_PULSE 2500

uint16_t angle_to_pulse(uint16_t angle);
uint16_t pulse_to_angle(uint16_t pulse);

// initializes a servo
Servo servo_init(
		TIM_HandleTypeDef *timer,
		const uint32_t channel,
		const uint8_t min,
		const uint8_t max
) {
	const Servo servo = (Servo) {
		.timer = timer,
		.channel = channel,
		.min = angle_to_pulse(min),
		.max = angle_to_pulse(max),
		.pos = 0,
	};
	return servo;
}

// converts an angle to a pulse width
uint16_t angle_to_pulse(const uint16_t angle) {
	return map(angle, MIN_ANGLE, MAX_ANGLE, MIN_PULSE, MAX_PULSE);
}

// converts a pulse width to an angle
uint16_t pulse_to_angle(const uint16_t pulse) {
	return map(pulse, MIN_PULSE, MAX_PULSE, MIN_ANGLE, MAX_ANGLE);
}

// returns the current servo position as an angle
uint8_t servo_angle(const volatile Servo *servo) {
	return pulse_to_angle(servo->pos);
}

// TODO handle pos/neg angles?
void servo_ease_to(
        volatile Servo *servo,
        const uint8_t target_angle,
        const uint64_t duration_ms,
        double (*easing_function)(double),
        TickType_t (*ticker)()
    ) {
    uint32_t ms_since_start = 0;
    //double x = 0.0;
    const uint8_t start_angle = servo_angle(servo);
    uint8_t next_angle = 0;
    const TickType_t ms_at_start = ticker();
    //printf("ms_at_start: %lu\r\n", ms_at_start);

    //printf("\r\n");
    while (true) {
        ms_since_start = ticker() - ms_at_start;
        //printf("ms since start: %lu\r\n", ms_since_start);
        if (ms_since_start >= duration_ms) {
            //next_angle = target_angle;
            //printf("breaking loop...\r\n");
            break;
        }
        //x = (double) ms_since_start / (double) duration_ms;
        next_angle = start_angle + (uint8_t) (easing_function((double) ms_since_start / (double) duration_ms) * (double) target_angle);
        //printf("x: %.2f, next_angle: %d\r\n", x, next_angle);
        // TODO validate stays within range
        //printf("x: %.2f, ms_since_start: %d, next_angle: %d\r\n", x, ms_since_start, next_angle);
        servo_rotate(servo, next_angle);
    }
    //printf("x: %.2f, ms_since_start: %d, next_angle: %d\r\n", x, ms_since_start, target_angle);
    servo_rotate(servo, target_angle);
}

// resets a servo to its neutral position
void servo_reset(volatile Servo *servo) {
	servo_rotate(servo, (servo->min + servo->max) / 2);
}

// rotates a servo to a specific angle
void servo_rotate(volatile Servo *servo, const uint8_t angle) {
	uint16_t new_pos = angle_to_pulse(angle);
    // constrain to available range (if needed)
	if (new_pos < servo->min) {
		new_pos = servo->min;
	} else if (new_pos > servo->max) {
		new_pos = servo->max;
	}
	__HAL_TIM_SET_COMPARE(servo->timer, servo->channel, new_pos);
	servo->pos = new_pos;
}
