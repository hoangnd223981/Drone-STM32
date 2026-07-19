#ifndef __SBUS_H
#define __SBUS_H

#include "main.h"
#include <stdint.h>
#include <stdbool.h>


#define low_value_filter_roll_pitch 0.1
#define yaw_i_value 0.002
#define thr_smoot_value 0.3
#define euler_max 10
#define yaw_v_max 90

#define throttle_v_max 100
#define low_value_filter_throttle 0.3
#define low_value_filter_yaw 0.3

#define low_value_filter_x_y 0.03
#define V_xy_max 200


#define RC_CHANNEL_MIN 990
#define RC_CHANNEL_MAX 2010
#define SBUS_MIN_OFFSET 172
#define SBUS_MID_OFFSET 992
#define SBUS_MAX_OFFSET 1811
#define SBUS_FRAME_SIZE 25
#define SIGNAL_TIMEOUT 200 


extern float roll_target, pitch_target, yaw_target, throttle_smoot;
extern float yaw_vel_target, throttle_vel_target;
extern uint8_t sbus_status;
extern uint16_t sbus_ch[17];


void SBUS_Init(UART_HandleTypeDef *huart);
void SBUS_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size);
uint8_t SBUS_Process(void);

#endif /* __SBUS_H */