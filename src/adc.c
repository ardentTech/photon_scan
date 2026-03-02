#include "adc.h"

// Initializes ADC1.
void adc_init(ADC_HandleTypeDef *hadc1, void (* error_handler)(void)) {
	ADC_ChannelConfTypeDef sConfig = {0};

	hadc1->Instance = ADC1;
	hadc1->Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV2;
	hadc1->Init.Resolution = ADC_RESOLUTION_12B;
	hadc1->Init.ScanConvMode = ADC_SCAN_ENABLE;
	hadc1->Init.ContinuousConvMode = DISABLE;
	hadc1->Init.DiscontinuousConvMode = DISABLE;
	hadc1->Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
	hadc1->Init.ExternalTrigConv = ADC_SOFTWARE_START;
	hadc1->Init.DataAlign = ADC_DATAALIGN_RIGHT;
	hadc1->Init.NbrOfConversion = 4;
	hadc1->Init.DMAContinuousRequests = ENABLE;
	hadc1->Init.EOCSelection = ADC_EOC_SINGLE_CONV;
	if (HAL_ADC_Init(hadc1) != HAL_OK) {
		error_handler();
	}

	sConfig.Channel = ADC_CHANNEL_0;
	sConfig.Rank = ADC_REGULAR_RANK_1;
	sConfig.SamplingTime = ADC_SAMPLETIME_3CYCLES;
	if (HAL_ADC_ConfigChannel(hadc1, &sConfig) != HAL_OK) {
		error_handler();
	}

	sConfig.Rank = ADC_REGULAR_RANK_2;
	if (HAL_ADC_ConfigChannel(hadc1, &sConfig) != HAL_OK) {
		error_handler();
	}

	sConfig.Rank = ADC_REGULAR_RANK_3;
	if (HAL_ADC_ConfigChannel(hadc1, &sConfig) != HAL_OK) {
		error_handler();
	}

	sConfig.Rank = ADC_REGULAR_RANK_4;
	if (HAL_ADC_ConfigChannel(hadc1, &sConfig) != HAL_OK) {
		error_handler();
	}
}