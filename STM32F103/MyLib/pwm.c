#include "pwm.h"

static float ticks_per_us = 1.0f;

void pwm_init(TIM_HandleTypeDef *htim)
{
    uint32_t timer_clk;
    
    if (htim->Instance == TIM1)
    {
        uint32_t pclk2 = HAL_RCC_GetPCLK2Freq();
        if ((RCC->CFGR & RCC_CFGR_PPRE2) == RCC_HCLK_DIV1)
            timer_clk = pclk2;    
        else
            timer_clk = pclk2 * 2;
    }
    else
    {
        uint32_t pclk1 = HAL_RCC_GetPCLK1Freq();
        if ((RCC->CFGR & RCC_CFGR_PPRE1) == RCC_HCLK_DIV1)
            timer_clk = pclk1;
        else
            timer_clk = pclk1 * 2;
    }

    uint32_t timer_freq = timer_clk / (htim->Init.Prescaler + 1);
    ticks_per_us = (float)timer_freq / 1000000.0f;
}

void pwm_start(TIM_HandleTypeDef *htim, uint32_t channel)
{
    HAL_TIM_PWM_Start(htim, channel);
}

void pwm_set_us(TIM_HandleTypeDef *htim, uint32_t channel, uint16_t us)
{
    if (us < 1000) us = 1000;
    else if (us > 2000) us = 2000;

    uint32_t ccr = (uint32_t)(us * ticks_per_us);

    if (ccr > htim->Instance->ARR) {
        ccr = htim->Instance->ARR;
    }

    __HAL_TIM_SET_COMPARE(htim, channel, ccr);
}