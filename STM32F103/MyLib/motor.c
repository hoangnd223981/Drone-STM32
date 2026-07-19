#include "motor.h"

#define CONSTRAIN(amt, low, high) ((amt)<(low)?(low):((amt)>(high)?(high):(amt)))

void esc_arm(TIM_HandleTypeDef *htim)
{
    pwm_set_us(htim, TIM_CHANNEL_1, ESC_MIN_US);
    pwm_set_us(htim, TIM_CHANNEL_2, ESC_MIN_US);
    pwm_set_us(htim, TIM_CHANNEL_3, ESC_MIN_US);
    pwm_set_us(htim, TIM_CHANNEL_4, ESC_MIN_US);
	
    HAL_Delay(ESC_ARM_TIME_MS);   
}       

void stop_esc(TIM_HandleTypeDef *htim)
{
    pwm_set_us(htim, TIM_CHANNEL_1, ESC_MIN_US);
    pwm_set_us(htim, TIM_CHANNEL_2, ESC_MIN_US);
    pwm_set_us(htim, TIM_CHANNEL_3, ESC_MIN_US);
    pwm_set_us(htim, TIM_CHANNEL_4, ESC_MIN_US);
}

void control_esc(TIM_HandleTypeDef *htim, int16_t m1, int16_t m2, int16_t m3, int16_t m4)
{
    m1 = CONSTRAIN(m1, ESC_MIN_US, ESC_MAX_US);
    m2 = CONSTRAIN(m2, ESC_MIN_US, ESC_MAX_US);
    m3 = CONSTRAIN(m3, ESC_MIN_US, ESC_MAX_US);
    m4 = CONSTRAIN(m4, ESC_MIN_US, ESC_MAX_US);

    pwm_set_us(htim, TIM_CHANNEL_1, (uint16_t)m1);
    pwm_set_us(htim, TIM_CHANNEL_2, (uint16_t)m2);
    pwm_set_us(htim, TIM_CHANNEL_3, (uint16_t)m3);
    pwm_set_us(htim, TIM_CHANNEL_4, (uint16_t)m4);
}

//void esc_calibrate(TIM_HandleTypeDef *htim)
//{
//    pwm_set_us(htim, TIM_CHANNEL_1, 2000);
//    pwm_set_us(htim, TIM_CHANNEL_2, 2000);
//    pwm_set_us(htim, TIM_CHANNEL_3, 2000);
//    pwm_set_us(htim, TIM_CHANNEL_4, 2000);
//    
//    HAL_Delay(4000); 

//    pwm_set_us(htim, TIM_CHANNEL_1, 1000);
//    pwm_set_us(htim, TIM_CHANNEL_2, 1000);
//    pwm_set_us(htim, TIM_CHANNEL_3, 1000);
//    pwm_set_us(htim, TIM_CHANNEL_4, 1000);

//    HAL_Delay(3000);
//}