#ifndef PHOTON_SCAN_ADC_H
#define PHOTON_SCAN_ADC_H

#include "stm32f7xx_hal.h"
#include "stm32f7xx_hal_adc.h"

void adc_init(ADC_HandleTypeDef *hadc1, void (*error_handler)(void));

#endif //PHOTON_SCAN_ADC_H