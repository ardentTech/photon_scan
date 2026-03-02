#include "dma.h"
#include "stm32f7xx_hal.h"
#include "stm32f7xx_hal_rcc_ex.h"

// Initializes DMA2.
void dma_init(void) {
    __HAL_RCC_DMA2_CLK_ENABLE();
    HAL_NVIC_SetPriority(DMA2_Stream0_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(DMA2_Stream0_IRQn);
}