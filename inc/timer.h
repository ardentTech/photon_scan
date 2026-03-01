#ifndef PHOTON_SCAN_TIMER_H
#define PHOTON_SCAN_TIMER_H

#include "stm32f7xx_hal.h"
#include "stm32f7xx_hal_tim.h"

void tim3_init(TIM_HandleTypeDef *htim3, void (*error_handler)(void));

#endif //PHOTON_SCAN_TIMER_H