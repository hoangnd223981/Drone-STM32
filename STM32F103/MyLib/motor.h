#ifndef __MOTOR_H
#define __MOTOR_H

#include "main.h"
#include "pwm.h"

#define ESC_ARM_TIME_MS 3000   
#define ESC_MIN_US      1000   
#define ESC_MAX_US      2000   
#define MOTOR_IDLE_US   1150   
#define MOTOR_MAX_US    1900   

void esc_arm(TIM_HandleTypeDef *htim);
void stop_esc(TIM_HandleTypeDef *htim);
void control_esc(TIM_HandleTypeDef *htim, int16_t m1, int16_t m2, int16_t m3, int16_t m4);
//void esc_calibrate(TIM_HandleTypeDef *htim);

#endif /* __MOTOR_H */