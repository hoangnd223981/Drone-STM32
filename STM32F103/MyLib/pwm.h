#ifndef __PWM_H
#define __PWM_H

#include "main.h"


void pwm_init(TIM_HandleTypeDef *htim);


void pwm_start(TIM_HandleTypeDef *htim, uint32_t channel);


void pwm_set_us(TIM_HandleTypeDef *htim, uint32_t channel, uint16_t us);

#endif /* __PWM_H */